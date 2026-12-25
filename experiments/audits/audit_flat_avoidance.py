"""Audit a stopped B0 flat avoidance bag without publishing any ROS data."""

import argparse
from collections import Counter, defaultdict
from contextlib import closing
from hashlib import sha256
import json
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np

from flat_nav2 import FRAME, GRID_TOPIC, PLAN_TOPIC

STAGE4 = Path(__file__).resolve().parents[1]/'stage4'
sys.path.insert(0,str(STAGE4))
from audit_online_bay_run import audit as audit_actuation
from online_bay_tracking import LEASE_TOPIC, MAP_TOPIC


CONTACT_PREFIX = '/inspection/contact/'


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()] if path.is_file() else []


def ns(header_stamp):
    return header_stamp.sec*1_000_000_000+header_stamp.nanosec


def seal(run, *, case='B0', feedback='svin2'):
    summary = json.loads((run/'summary.json').read_text())
    parts = sorted((run/'raw').glob('*.db3'))
    eligible = feedback=='svin2' or (case=='B1' and feedback=='fusion'
                                     and summary.get('estimator_source')=='b1_surveyed_apriltag_stereo')
    if not eligible or case not in ('B0','B1','T5') or summary.get('case')!=case or summary.get('feedback_source')!=feedback:
        raise ValueError(f'expected estimated-feedback {case}')
    if not (run/'config_snapshot/flat_nav2.yaml').is_file():
        raise ValueError('run did not capture the flat Nav2 profile')
    if not parts or not (run/'raw/metadata.yaml').is_file() or summary.get('process_exit',{}).get('bag')!=0:
        raise ValueError('requires an already stopped and sealed recorder')
    return summary,parts


def grid_geometry(grid):
    g = grid.info
    p,q = g.origin.position,g.origin.orientation
    if (grid.header.frame_id!=FRAME or not g.height or not g.width or
            not math.isfinite(g.resolution) or not g.resolution>0. or
            ns(grid.header.stamp)<=0 or ns(grid.header.stamp)!=ns(g.map_load_time)
            or len(grid.data)!=g.height*g.width or not all(map(math.isfinite,(p.x,p.y,q.x,q.y,q.z,q.w)))
            or max(abs(q.x),abs(q.y),abs(q.z),abs(q.w-1.))>1e-9
            or not np.isin(grid.data,(-1,0,100)).all()):
        return None
    return dict(stamp_ns=ns(grid.header.stamp),origin_xy_m=[p.x,p.y],shape=[g.height,g.width],
                resolution_m=g.resolution,unknown=int(np.count_nonzero(np.asarray(grid.data)==-1)),
                free=int(np.count_nonzero(np.asarray(grid.data)==0)),
                occupied=int(np.count_nonzero(np.asarray(grid.data)==100)))


def plan_points(path):
    tick = ns(path.header.stamp)
    if path.header.frame_id!=FRAME or tick<=0 or len(path.poses)<2:
        return None
    points = []
    for item in path.poses:
        if item.header.frame_id!=FRAME or ns(item.header.stamp)!=tick:
            return None
        p = item.pose.position
        if not all(map(math.isfinite,(p.x,p.y,p.z))):
            return None
        points.append((p.x,p.y,p.z))
    if max(p[2] for p in points)-min(p[2] for p in points)>1e-6:
        return None
    return points


def load_streams(parts):
    from nav_msgs.msg import OccupancyGrid, Path as PathMessage
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker

    wanted = {MAP_TOPIC:Octomap, GRID_TOPIC:OccupancyGrid, PLAN_TOPIC:PathMessage, LEASE_TOPIC:String}
    native,grids,plans = defaultdict(set),defaultdict(list),defaultdict(list)
    leases,contacts = [],Counter()
    invalid = Counter()
    with_metadata = set()
    for part in parts:
        with closing(sqlite3.connect(part.resolve().as_uri()+'?mode=ro',uri=True,timeout=1.)) as conn:
            topics = dict(conn.execute('SELECT id,name FROM topics'))
            types = {i:wanted[t] if t in wanted else Marker for i,t in topics.items()
                     if t in wanted or t.startswith(CONTACT_PREFIX)}
            with_metadata.update(topics[i] for i in types if topics[i].startswith(CONTACT_PREFIX))
            if not types:
                continue
            placeholders = ','.join('?' for _ in types)
            for i,when,data in conn.execute(f'SELECT topic_id,timestamp,data FROM messages '
                                           f'WHERE topic_id IN ({placeholders}) ORDER BY id',tuple(types)):
                topic,msg = topics[i],deserialize_message(data,types[i])
                if topic==LEASE_TOPIC:
                    leases.append(json.loads(msg.data))
                elif topic==MAP_TOPIC:
                    tick = ns(msg.header.stamp)
                    if (tick>0 and msg.id=='ColorOcTree' and not msg.binary and msg.data
                            and msg.header.frame_id==FRAME and math.isfinite(msg.resolution) and msg.resolution>0.):
                        native[tick].add(sha256(msg.data.tobytes()).hexdigest())
                    else:
                        invalid['native_map'] += 1
                elif topic==GRID_TOPIC:
                    geometry = grid_geometry(msg)
                    if geometry is not None:
                        grids[geometry['stamp_ns']].append((when,msg,geometry))
                    else:
                        invalid['projection'] += 1
                elif topic==PLAN_TOPIC:
                    if (points := plan_points(msg)) is not None:
                        plans[ns(msg.header.stamp)].append((when,points))
                    else:
                        invalid['candidate_path'] += 1
                else:
                    contacts[topic] += 1
    return native,grids,plans,leases,contacts,with_metadata,invalid


def audit_links(native,grids,plans,leases,tracking):
    flat_planners=('SmacPlanner2D','SmacPlanner2D_and_rolling_local')
    completed = [r for r in tracking if r.get('kind')=='tracking_job_completed' and r.get('planner') in flat_planners]
    trace_certified = {r['source_stamp_ns'] for r in completed if r.get('result')=='certified_nav2_path'}
    linked = []
    for tick, paths in sorted(plans.items()):
        for _,points in paths:
            native_n,projection_n = len(native.get(tick,())),len(grids.get(tick,()))
            linked.append(dict(source_ns=tick, native_payloads_at_stamp=native_n,
                               projected_grids_at_stamp=projection_n, points=len(points),
                               trace_has_certified_path_at_stamp=tick in trace_certified,
                               measured_slab_depth_m=-points[0][2],
                               start_map_xy_m=points[0][:2],goal_map_xy_m=points[-1][:2],
                               path_length_m=sum(math.dist(a,b) for a,b in zip(points,points[1:]))))
    counts = Counter(r.get('result','unclassified') for r in completed)
    statuses = Counter(r['nav2_status'] for r in completed if r.get('nav2_status'))
    jobs = dict(dispatched=sum(r.get('kind')=='tracking_job_dispatched' for r in tracking),
                completed=len(completed), results=dict(counts), nav2_statuses=dict(statuses),
                exceptions=dict(Counter(r.get('reason','unknown') for r in tracking
                                        if r.get('kind')=='tracking_job_failed')),
                waiting=dict(Counter(r.get('reason','unknown') for r in tracking
                                     if r.get('kind')=='tracking_waiting')),
                completed_on_latest_snapshot=sum(r['source_stamp_ns']==r['latest_native_ns'] for r in completed),
                certified_detours_while_direct_segment_blocked=sum(
                    r.get('result')=='certified_nav2_path' and r.get('direct_certified') is False for r in completed))
    provenance = dict(native_source_stamps=len(native),
                      projected_grids=sum(map(len,grids.values())),
                      projected_grids_with_one_exact_native_source=sum(
                          len(v) for tick,v in grids.items() if len(native.get(tick,()))==1),
                      candidate_paths=len(linked),
                      candidates_with_one_exact_native_source_and_a_projection=sum(
                          r['native_payloads_at_stamp']==1 and r['projected_grids_at_stamp']>0 for r in linked),
                      guidance_messages=len(leases), guidance_with_exact_recorded_map_digest=sum(
                          r.get('native_payload_sha256') in native.get(r.get('map_source_ns'),()) for r in leases),
                      candidate_links=linked)
    if any(r.get('planner')==flat_planners[1] for r in completed):
        provenance['swept_guidance_sources']=dict(Counter(
            r['motion_source'] for r in leases if r.get('motion_source')))
    return jobs,provenance,trace_certified


def representative(native,grids,plans,certified):
    for tick in sorted(plans,key=lambda t:(t in certified,t),reverse=True):
        if len(native.get(tick,()))!=1 or not grids.get(tick):
            continue
        # The figure is a source-stamp linkage, not a DDS ordering claim.
        # Distinct payloads with the same stamp are left out of the figure.
        maps = grids[tick]
        if len({(tuple(geometry['origin_xy_m']),tuple(geometry['shape']),geometry['resolution_m'],
                 sha256(msg.data.tobytes()).digest()) for _,msg,geometry in maps})!=1:
            continue
        _,grid,geometry = maps[-1]
        _,points = plans[tick][-1]
        return grid,geometry,points
    for tick in sorted(grids,reverse=True):
        if len(native.get(tick,()))==1:
            _,grid,geometry = grids[tick][-1]
            return grid,geometry,None
    return None


def draw(plot_path, selected):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.patches import Patch
    import matplotlib.pyplot as plt

    grid,geometry,points = selected
    h,w = geometry['shape']
    ox,oy = geometry['origin_xy_m']
    res = geometry['resolution_m']
    values = np.asarray(grid.data).reshape(h,w)
    palette = ('#e5e8ed','#ffffff','#253142')
    fig,ax = plt.subplots(figsize=(7.5,5.8),layout='constrained')
    ax.imshow(values,origin='lower',interpolation='nearest',extent=(ox,ox+w*res,oy,oy+h*res),
              cmap=ListedColormap(palette),norm=BoundaryNorm([-1.5,-.5,.5,100.5],3))
    handles = [Patch(color=c,label=l) for c,l in zip(palette,('Unknown','Observed free','Occupied'))]
    if points:
        x,y,_ = zip(*points)
        path, = ax.plot(x,y,'-',lw=2,color='#007f86',label='Nav2 candidate')
        start = ax.scatter(x[0],y[0],color='#289d6a',label='Start',zorder=5)
        goal = ax.scatter(x[-1],y[-1],color='#ca6325',label='Goal',zorder=5)
        handles += [path,start,goal]
    ax.set(xlabel='stage3_map X (m)',ylabel='stage3_map Y (m)',
           title='B0 observed fixed-depth slab\n' + ('Nav2 candidate, not a travelled track'
                                                     if points else 'No linked Nav2 candidate available'))
    ax.legend(handles=handles,loc='best',fontsize=8)
    with plot_path.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=150)
    plt.close(fig)
    return {'source_ns':geometry['stamp_ns'],'projected_grid':geometry,'includes_candidate':bool(points)}


def audit(run, plot_path=None):
    summary,parts = seal(run)
    pilot = rows(run/'pilot.jsonl')
    if any(r.get('feedback_source')!='svin2' for r in pilot):
        raise ValueError('mixed or absent feedback source in pilot events')
    tracking = rows(run/'live_3d_actual_start.jsonl')
    native,grids,plans,leases,contacts,contact_topics,invalid = load_streams(parts)
    jobs,provenance,certified = audit_links(native,grids,plans,leases,tracking)
    finished = any(r['event']=='task_finished' for r in pilot)
    terminal = next((r for r in reversed(pilot) if r['event'] in ('run_finished','run_failed')),None)
    motion = audit_actuation(run) if finished and terminal is not None else None
    report = dict(run=run.name, feedback_source='svin2', survey_handoff_seen=finished, terminal_event=terminal,
                  runner_completed=summary['completed'], route_goal_reported=any(
                      r['event']=='live_bay_goal_reached' for r in pilot),
                  planner_jobs=jobs, stamp_linkage=provenance, invalid_stream_records=dict(invalid),
                  contact_topics_in_bag=sorted(contact_topics), contact_messages=dict(contacts),
                  contact_abort=bool(terminal and terminal.get('reason')=='scene_contact'),
                  post_handoff_motion=motion,
                  scope='sealed source-stamp audit; truth only for offline scoring and candidate paths are not motion')
    if plot_path is not None:
        selected = representative(native,grids,plans,certified)
        report['figure'] = draw(plot_path,selected) if selected else None
    return report


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--plot',type=Path,help='write one exact-stamp observed grid and candidate if available')
    parser.add_argument('--out',type=Path,help='write a new JSON report instead of stdout')
    opts = parser.parse_args()
    for path in (opts.plot,opts.out):
        if path is not None and path.exists():
            parser.error(f'refusing to overwrite {path}')
    if opts.plot is not None and opts.out is not None and opts.plot.resolve()==opts.out.resolve():
        parser.error('plot and JSON files must differ')
    report = json.dumps(audit(opts.run,opts.plot),indent=2,allow_nan=False)+'\n'
    if opts.out:
        with opts.out.open('x') as f:
            f.write(report)
    else:
        print(report,end='')
