"""Audit the sealed B0 known-fixture demo. Truth is read only for offline scoring."""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from contextlib import closing
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sqlite3
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from audit_flat_avoidance import (
    CONTACT_PREFIX, LEASE_TOPIC, MAP_TOPIC, audit_actuation, grid_geometry, ns, plan_points, rows, seal,
)
from audit_online_bay_run import POSE, RAW_IMAGES, TRUTH
from b1_current_gate import APPLIED_TOPIC, EXPECTED_NED_MPS, REQUEST_TOPIC
from flat_known_fixture import BASIN_HI, BASIN_LO, KNOWN_CONTACT, KNOWN_GOAL_NE, POST_NE, POST_RADIUS_M
from flat_nav2 import FRAME, KNOWN_GRID_TOPIC, PLAN_TOPIC
from online_bay_tracking import (
    GOAL_TOLERANCE_M, KNOWN_ADVICE_AGE_NS, LEASE_AGE_NS, SETTLED_SPEED_MPS,
    TF_TOPIC, certificate_hash, known_route_advice,
)
from online_plan_handoff import LivePose, MapKey, live_input_rejection

CAMERAS = tuple(f'/stage3/stereo/{eye}/camera_info' for eye in ('left', 'right'))
STATUS = '/stage2/feedback/status'
FIDUCIAL_POSE = '/stage3/b1_fiducial/odometry'
FIDUCIAL_QUALITY = '/stage3/b1_fiducial/quality'
FIDUCIAL_SOURCE = 'b1_surveyed_apriltag_stereo'
PROVENANCE = 'declared_sim_fixture'
NS = 1_000_000_000
MAX_MAP_AGE_NS = 1_500_000_000


def fixture_scene(path):
    scene = ET.parse(path).getroot()
    vehicle = scene.find("./include/arg[@name='vehicle_name'][@value='bluerov2']/..")
    post = scene.find(f"./static[@name='{KNOWN_CONTACT}'][@type='cylinder']")
    contact = scene.find(f"./contact[@name='collision_{KNOWN_CONTACT}']/ros_publisher")
    if vehicle is None or post is None or contact is None:
        raise ValueError('known fixture, its contact publisher, and the vehicle spawn must be in the sealed scene')
    spawn = tuple(map(float, vehicle.find("arg[@name='xyz']").attrib['value'].split()))
    rpy = tuple(map(float, vehicle.find("arg[@name='rpy']").attrib['value'].split()))
    xyz = tuple(map(float, post.find('world_transform').attrib['xyz'].split()))
    radius = float(post.find('dimensions').attrib['radius'])
    if (len(spawn)!=3 or len(rpy)!=3 or len(xyz)!=3 or not all(map(math.isfinite,(*spawn,*rpy,*xyz,radius)))
            or not np.allclose(rpy,0.,atol=1e-8,rtol=0.)
            or not math.isclose(radius,POST_RADIUS_M,abs_tol=1e-8)
            or not np.allclose(np.asarray(xyz[:2])-spawn[:2],POST_NE,atol=1e-8,rtol=0.)):
        raise ValueError('the sealed world does not match the declared north-aligned known fixture')
    expected = {r.attrib['topic'] for r in scene.findall('contact/ros_publisher')
                if r.get('topic','').startswith(CONTACT_PREFIX)}
    return spawn, radius, expected, contact.attrib['topic']


def read_streams(parts):
    from geometry_msgs.msg import Vector3
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    kinds={MAP_TOPIC:Octomap, KNOWN_GRID_TOPIC:OccupancyGrid, PLAN_TOPIC:RosPath,
           REQUEST_TOPIC:Vector3, APPLIED_TOPIC:Vector3,
           LEASE_TOPIC:String, STATUS:String, POSE:Odometry, TRUTH:Odometry,
           FIDUCIAL_POSE:Odometry, FIDUCIAL_QUALITY:String,
           TF_TOPIC:TFMessage, **dict.fromkeys(CAMERAS,CameraInfo)}
    records,contact_count,topics=defaultdict(list),Counter(),set()
    for part in parts:
        with closing(sqlite3.connect(part.resolve().as_uri()+'?mode=ro',uri=True,timeout=1.)) as conn:
            ids=dict(conn.execute('SELECT id,name FROM topics'))
            topics.update(ids.values())
            use={i:t for i,t in ids.items() if t in kinds or t.startswith(CONTACT_PREFIX)}
            if not use:
                continue
            terms=','.join('?' for _ in use)
            sql=f'SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ({terms}) ORDER BY id'
            for i,receive,raw in conn.execute(sql,tuple(use)):
                topic=ids[i]
                if topic.startswith(CONTACT_PREFIX):
                    contact_count[topic]+=1
                else:
                    records[topic].append((receive,deserialize_message(raw,kinds[topic])))
    return records,topics,contact_count


def vec(msg, attrs=('x','y','z')):
    return tuple(getattr(msg,n) for n in attrs)


def surveyed_source_evidence(records,pilot,graph):
    # Snapshot versions without the aid topics still carry the original
    # selected odometry, source quality and independently recorded truth graph.
    def signature(msg):
        p,t=msg.pose.pose,msg.twist.twist
        return (msg.header.frame_id,msg.child_frame_id,vec(p.position),vec(p.orientation,('x','y','z','w')),
                vec(t.linear),vec(t.angular))

    original={ns(m.header.stamp):signature(m) for _,m in records[FIDUCIAL_POSE]}
    selected={ns(m.header.stamp):signature(m) for _,m in records[POSE]}
    quality={}
    for _,message in records[FIDUCIAL_QUALITY]:
        status=json.loads(message.data)
        if (status.get('estimator_source')==FIDUCIAL_SOURCE and status.get('truth_comparison') is False
                and status.get('horizontal_valid') is True and status.get('reason') in (
                    'fiducial_stereo_admitted','fiducial_imu_propagated_valid')):
            quality[status['source_ns']]=status['reason']
    used={r['source_pose_ns'] for r in pilot if r['event'] in (
        'live_bay_tracking_sample','live_bay_station_sample','live_bay_route_hold_sample')}
    shared=original.keys()&selected.keys()&quality.keys()
    linked=set()
    if shared:
        first=min(shared)
        a,b=original[first],selected[first]
        heading=Rotation.from_quat(b[3])*Rotation.from_quat(a[3]).inv()
        translation=np.asarray(b[2])-heading.apply(a[2])
        # FeedbackContract anchors the initial XY/yaw once and leaves depth
        # and body-frame twist untouched. Verify this exact fixed-gauge rule
        # against every control epoch rather than comparing unaligned poses.
        if np.linalg.norm(heading.apply([0.,0.,1.])-[0.,0.,1.])<=1e-9 and abs(translation[2])<=1e-9:
            for t in used&shared:
                a,b=original[t],selected[t]
                if (a[:2]==b[:2]==('local_ned','bluerov2/base_link') and a[4:]==b[4:]
                        and np.linalg.norm(heading.apply(a[2])+translation-b[2])<=1e-9
                        and ((heading*Rotation.from_quat(a[3])).inv()*Rotation.from_quat(b[3])).magnitude()<=1e-9):
                    linked.add(t)
    expected_node={'stage3_b1_fiducial_aid'}
    publishers={k:sorted({r['node'] for r in graph[k].get('publishers',[])})
                for k in (FIDUCIAL_POSE,FIDUCIAL_QUALITY) if k in graph}
    return dict(passed=bool(used and used==linked and all(set(nodes)==expected_node for nodes in publishers.values())),
                controller_pose_epochs=len(used),exact_paired_nontruth_epochs=len(linked),
                matched_quality=dict(Counter(quality[t] for t in linked)),recorded_graph_publishers=publishers,
                graph_aid_topics_listed=bool(publishers))


def interval(t, begin, end):
    return type(t) is int and t>0 and (begin is None or t>=begin) and (end is None or t<=end)


def matches_transform(ticks, digests, map_t, pose_t, digest):
    # The runtime permits a tight bracket at the map and at the pose, but
    # rejects a gauge change between them. Match the certificate's exact hash.
    lo=bisect_right(ticks,map_t)-1
    hi=bisect_left(ticks,pose_t)
    return (isinstance(digest,str) and lo>=0 and hi<len(ticks)
            and map_t-ticks[lo]<=100_000_000 and ticks[hi]-pose_t<=100_000_000
            and all(digest in digests[s] for s in ticks[lo:hi+1]))


def control_sample_matches_advice(row, ticks, opinions, poses, status, native, tf_ticks, digests):
    t,pose_t,map_t = row['source_ns'],row.get('source_pose_ns'),row.get('map_source_ns')
    p = poses.get(pose_t)
    if (not p or row.get('actual_ned_m')!=list(p[0]) or row.get('map_provenance')!=PROVENANCE
            or map_t not in native):
        return False
    for i in range(bisect_right(ticks,t)-1,bisect_left(ticks,t-KNOWN_ADVICE_AGE_NS)-1,-1):
        advice = opinions[i]
        digest = advice['tf_sha256']
        if not matches_transform(tf_ticks,digests,map_t,pose_t,digest):
            continue
        if row.get('goal_ned_m')!=advice.get('goal_ned_m'):
            continue
        for native_hash,resolution in native[map_t]:
            for s in status.get(pose_t,()):
                pose = LivePose(pose_t,p[1],p[0],s)
                candidate = known_route_advice(advice,t,pose,(map_t,native_hash,resolution),digest,MAX_MAP_AGE_NS)
                if candidate is not None:
                    return True
    return False


def segment_dist(point, start, stop):
    point,start,stop = map(np.asarray,(point,start,stop))
    delta=stop-start
    portion=float(np.clip((point-start)@delta/max(delta@delta,1e-15),0.,1.))
    return float(np.linalg.norm(point-(start+portion*delta)))


def stop_intervals(pilot,handoff,end):
    if handoff is None or end is None:
        return None
    active=None
    prior=handoff
    duration=Counter()
    transitions=Counter()
    for row in pilot:
        t,event=row['source_ns'],row.get('event')
        if not handoff<=t<=end or event not in ('live_bay_tracking_stop','live_bay_tracking_started'):
            continue
        if active is not None:
            duration[active]+=t-prior
        active=row.get('reason','unknown') if event=='live_bay_tracking_stop' else None
        if active is not None:
            transitions[active]+=1
        prior=t
    if active is not None:
        duration[active]+=end-prior
    return dict(reason_entries=dict(transitions),
                source_duration_s={reason:elapsed/NS for reason,elapsed in duration.items()},
                total_source_stopped_s=sum(duration.values())/NS)


def score_motion(track,radius,goal_event,handoff,stop):
    pos=np.asarray([row[1] for row in track])
    if not len(pos):
        return None
    ticks=np.asarray([row[0] for row in track],dtype=np.int64)
    speeds=np.asarray([row[2] for row in track])
    gaps=np.diff(ticks)/NS
    post=np.asarray(POST_NE)
    goal=np.asarray(KNOWN_GOAL_NE)
    n,e=pos[:,:2].T
    # Test a continuous northward intersection with the post centre line.
    crossings=[]
    for i in np.flatnonzero((n[:-1]<post[0])&(n[1:]>=post[0])):
        if gaps[i]>.10:
            continue
        f=(post[0]-n[i])/(n[i+1]-n[i])
        crossings.append(dict(source_s=(int(ticks[i])-handoff)/NS+float(f*gaps[i]),
                              east_m=float(e[i]+f*(e[i+1]-e[i]))))
    min_center_m=min(
        (segment_dist(post,a,b) for a,b in zip(pos[:-1,:2],pos[1:,:2])),
        default=float(np.linalg.norm(pos[0,:2]-post)),
    )
    goal_errors=np.linalg.norm(pos[:,:2]-goal,axis=1)
    hold=dict(controller_logged=False,offline_complete_10s=False)
    if goal_event is not None:
        goal_t,reported=goal_event['source_ns'],goal_event.get('goal_hold_ns',0)
        duration_ns=10*NS
        selection=(ticks>=goal_t-duration_ns)&(ticks<=goal_t)
        start_precedes=bool((ticks<=goal_t-duration_ns).any())
        end_covers=bool(len(ticks[selection]) and goal_t-int(ticks[selection][-1])<=50_000_000)
        observed_ticks=ticks[selection]
        coverage=bool(start_precedes and end_covers and len(observed_ticks)>1
                      and int(observed_ticks[0])-(goal_t-duration_ns)<=50_000_000
                      and np.diff(observed_ticks).max()<=100_000_000)
        hold=dict(controller_logged=True,controller_hold_s=reported/NS,
                  controller_goal_error_m=goal_event.get('goal_error_m'),
                  offline_complete_10s=bool(reported>=duration_ns and coverage),
                  truth_samples=int(selection.sum()))
        if selection.any():
            hold_displacement=float(np.linalg.norm(pos[selection,:2]-pos[selection,:2][0],axis=1).max())
            hold.update(truth_peak_horizontal_goal_error_m=float(goal_errors[selection].max()),
                        truth_stayed_at_declared_goal=bool(
                            coverage and reported>=duration_ns
                            and goal_errors[selection].max()<=GOAL_TOLERANCE_M),
                        truth_final_horizontal_goal_error_m=float(goal_errors[selection][-1]),
                        truth_peak_speed_mps=float(speeds[selection].max()),
                        truth_peak_offset_from_first_hold_sample_m=hold_displacement,
                        truth_stayed_within_0p10_m_of_hold_start=bool(
                            coverage and reported>=duration_ns and hold_displacement<=.10),
                        truth_max_abs_depth_from_hold_start_m=float(
                            abs(pos[selection,2]-pos[selection,2][0]).max()))
    straight_hits=segment_dist(post,(0.,0.),goal)<radius
    finish_after_post=bool(n[-1]>post[0]+radius)
    outside=np.flatnonzero(~((pos>=np.asarray(BASIN_LO))&(pos<=np.asarray(BASIN_HI))).all(axis=1))
    return dict(
        world_truth_use='offline scoring only',samples=len(track),
        first_relative_ned_m=pos[0].tolist(),last_relative_ned_m=pos[-1].tolist(),
        max_north_m=float(n.max()), maximum_abs_east_m=float(abs(e).max()),
        horizontal_travel_m=float(np.linalg.norm(np.diff(pos[:,:2],axis=0),axis=1).sum()),
        closest_center_to_post_axis_m=min_center_m,
        closest_vehicle_center_to_post_surface_m=min_center_m-radius,
        planned_straight_spawn_goal_hits_post=bool(straight_hits),
        forward_post_axis_crossings=crossings, finished_beyond_post_surface=finish_after_post,
        physically_side_routed=bool(straight_hits and crossings and finish_after_post and min_center_m>radius),
        every_truth_center_inside_declared_basin=not len(outside),
        first_truth_basin_exit_after_handoff_s=None if not len(outside) else (
            int(ticks[outside[0]])-handoff)/NS,
        max_truth_gap_source_s=float(gaps.max()) if len(gaps) else None,
        terminal_sample_age_s=(stop-int(ticks[-1]))/NS,
        final_horizontal_goal_error_m=float(goal_errors[-1]),terminal_hold=hold)


def aligned_samples(track,poses,anchor):
    """Compare both traces in spawn coordinates, never align at the endpoint."""
    if not track or not isinstance(anchor,list) or len(anchor)!=4 or not all(map(math.isfinite,anchor)):
        return []
    truth_ticks=[r[0] for r in track]
    samples=[]
    c,s=math.cos(anchor[3]),math.sin(anchor[3])
    rotation=np.asarray(((c,s),(-s,c)))
    for tick,(position,frames,*_) in sorted(poses.items()):
        j=bisect_left(truth_ticks,tick)
        if j<len(track) and truth_ticks[j]==tick:
            truth=np.asarray(track[j][1][:2])
        elif 0<j<len(track) and truth_ticks[j]-truth_ticks[j-1]<=20_000_000:
            u=(tick-truth_ticks[j-1])/(truth_ticks[j]-truth_ticks[j-1])
            truth=(1-u)*np.asarray(track[j-1][1][:2])+u*np.asarray(track[j][1][:2])
        else:
            continue
        if frames!=('local_ned','bluerov2/base_link') or not all(map(math.isfinite,position)):
            continue
        estimate=rotation@(np.asarray(position[:2])-anchor[:2])
        samples.append((tick,estimate,truth,estimate-truth))
    return samples


def estimate_alignment(track,poses,anchor):
    samples=aligned_samples(track,poses,anchor)
    if not samples:
        return None
    _,estimate,truth,error=samples[-1]
    peak=max(samples,key=lambda a:math.hypot(*a[3]))
    return dict(scope='offline only, fixed startup anchor alignment then exact/interpolated world truth',
                compared_source_samples=len(samples),
                peak_horizontal_position_difference_m=math.hypot(*peak[3]),
                peak_error_after_handoff_s=(peak[0]-track[0][0])/NS,
                final_estimated_relative_ne_m=estimate.tolist(),
                final_world_truth_relative_ne_m=truth.tolist(),
                final_estimate_minus_truth_ne_m=error.tolist(),
                final_aligned_actual_age_s=(track[-1][0]-samples[-1][0])/NS)


def figure(path,track,radius,motion,aligned,*,case='B0',feedback='svin2'):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib.patches import Circle, Rectangle
    import matplotlib.pyplot as plt

    fig,ax=plt.subplots(figsize=(8.5,5.1),layout='constrained')
    lo,hi=BASIN_LO,BASIN_HI
    ax.add_patch(Rectangle(lo[:2],hi[0]-lo[0],hi[1]-lo[1],facecolor='#eff6f5',
                           edgecolor='#6b7478',lw=1,ls='--',label='Declared known boundary'))
    ax.add_patch(Circle(POST_NE,radius,color='#783a25',label='Post in sealed scene'))
    ax.plot([0,KNOWN_GOAL_NE[0]],[0,KNOWN_GOAL_NE[1]],'--',lw=1,color='#867d76',
            label='Blocked straight line')
    points=np.asarray([row[1] for row in track])
    ax.plot(points[:,0],points[:,1],color='#08766a',lw=2.3,label='Actual trajectory (truth audit only)')
    extent=points[:,:2]
    estimate_label='SVIn2' if feedback=='svin2' else 'Surveyed stereo + IMU'
    if aligned:
        estimates=np.asarray([row[1] for row in aligned])
        ax.plot(estimates[:,0],estimates[:,1],color='#704fa0',lw=1.8,label=f'{estimate_label} estimate used by controller')
        ax.scatter(*estimates[-1],s=30,color='#704fa0',marker='x')
        extent=np.concatenate((extent,estimates))
    ax.scatter(*KNOWN_GOAL_NE,s=85,marker='*',color='#bf7a15',label='Goal')
    ax.scatter(*points[-1,:2],s=42,color='#244e79',label='Actual endpoint')
    ax.set(xlabel='North from spawn (m)',ylabel='East from spawn (m)',aspect='equal',
           xlim=(min(lo[0],extent[:,0].min())-.15,max(hi[0],extent[:,0].max())+.15),
           ylim=(min(lo[1],extent[:,1].min())-.22,max(hi[1],extent[:,1].max())+.22),
           title=f'Known-fixture {case} | Nav2 declared map, {estimate_label} feedback\n'
                 + ('Executed side detour' if motion['physically_side_routed'] else 'Partial physical trajectory'))
    ax.legend(loc='upper left',fontsize=7)
    with path.open('xb') as stream:
        fig.savefig(stream,format='png',dpi=160)
    plt.close(fig)


def fixed_current_evidence(pilot, records, expected_ned_mps=EXPECTED_NED_MPS):
    expected = list(expected_ned_mps)
    release = next((a['source_ns'] for a in pilot if a['event']=='support_release_requested'), None)
    enable = [a for a in pilot if a['event']=='b1_current_enabled']
    requests = [a for a in pilot if a['event']=='b1_current_requested']
    applied = [a for a in pilot if a['event']=='b1_current_applied']
    paired = bool(len(enable)==len(applied)==1 and release is not None
                  and enable[0]['source_ns']<=applied[0]['source_ns']<release
                  and any(enable[0]['source_ns']<=a['source_ns']<=applied[0]['source_ns']
                          and a['source_ns']==applied[0]['request_source_ns'] for a in requests))
    same_pilot = all(a.get('velocity_ned_mps')==expected for a in (*requests,*applied))
    wire = {t:[vec(row) for _,row in records[t]] for t in (REQUEST_TOPIC,APPLIED_TOPIC)}
    wire_ok = all(values and all(list(v)==expected for v in values) for values in wire.values())
    return dict(passed=bool(paired and same_pilot and wire_ok),expected_ned_mps=expected,
                applied_before_support_release=paired,all_vectors_match=bool(same_pilot and wire_ok),
                request_count=len(wire[REQUEST_TOPIC]),physics_ack_count=len(wire[APPLIED_TOPIC]))


def station_evidence(pilot, goal, poses, statuses, native, tf_ticks, digests):
    samples = [x for x in pilot if x.get('event')=='live_bay_station_sample']
    if goal is None:
        return dict(passed=False,samples=len(samples),qualified_samples=0,hold_trace_samples=0)
    t0 = goal['source_ns'] - goal.get('goal_hold_ns',0)
    tx = goal.get('goal_ned_m')
    held = []
    qualification = 0
    for row in samples:
        t, stamp, map_t = row['source_ns'],row.get('source_pose_ns'),row.get('map_source_ns')
        p=poses.get(stamp)
        if (p is None or map_t not in native or not 0 <= t-map_t <= MAX_MAP_AGE_NS
                or row.get('actual_ned_m')!=list(p[0]) or row.get('map_provenance')!=PROVENANCE
                or row.get('target_ned_m')!=tx
                or not matches_transform(tf_ticks,digests,map_t,stamp,row.get('tf_sha256'))):
            continue
        key=MapKey(map_t,FRAME,row.get('clock_map_id'),row['tf_sha256'])
        if not any(live_input_rejection(t,key,LivePose(stamp,p[1],p[0],a),MAX_MAP_AGE_NS) is None
                   for a in statuses.get(stamp,())):
            continue
        qualification += 1
        if t0<=t<=goal['source_ns'] and row.get('hold_since_ns') == t0:
            held.append(t)
    held = sorted(set(held))
    gaps = np.diff([t0,*held,goal['source_ns']])
    okay = (len(held)>=2 and gaps.max()<=500_000_000 and qualification==len(samples)
            and any(x.get('event')=='live_bay_station_acquired' and x['source_ns']<=t0 for x in pilot))
    return dict(passed=bool(okay),samples=len(samples),qualified_samples=qualification,
                hold_trace_samples=len(held),max_hold_trace_gap_s=float(gaps.max()/NS))


def audit(run,plot=None,*,case='B0',feedback='svin2',weak_current_demo=False):
    summary,parts=seal(run,case=case,feedback=feedback)
    if case=='T5':
        from t5_current_driver import profile_for

        profile_for(run/'config_snapshot/condition.yaml')
    elif case=='B1':
        from b1_current_gate import validate_snapshot

        expected_current=validate_snapshot(run/'config_snapshot',allow_weak_demo=weak_current_demo)
        if weak_current_demo and expected_current==EXPECTED_NED_MPS:
            raise ValueError('weak-current audit requires its labelled config snapshot')
    params=yaml.safe_load((run/'config_snapshot/flat_nav2.yaml').read_text())
    if params['global_costmap']['global_costmap']['ros__parameters']['octomap_projection']['map_topic']!=KNOWN_GRID_TOPIC:
        raise ValueError('not the declared known-map planning profile')
    if params['planner_server']['ros__parameters']['GridBased']['plugin']!='nav2_smac_planner/SmacPlanner2D':
        raise ValueError('sealed known fixture must use native Nav2 SmacPlanner2D')
    spawn,radius,expected_contacts,post_contact=fixture_scene(run/'config_snapshot/world.scn')
    pilot=rows(run/'pilot.jsonl')
    anchor=next((r.get('anchor') for r in pilot if r.get('event')=='task_started'),None)
    handoff=next((r['source_ns'] for r in pilot if r.get('event')=='task_finished'),None)
    terminal=next((r for r in reversed(pilot) if r.get('event') in ('run_finished','run_failed')),None)
    stop=terminal['source_ns'] if terminal else None
    goal_event=next((r for r in reversed(pilot) if r.get('event')=='live_bay_goal_reached'),None)
    records,topics,contacts=read_streams(parts)
    capture_cfg=(run/'config_snapshot/tracking_recording_scope.json').is_file()
    graph=json.loads((run/'graph.json').read_text()) if (run/'graph.json').is_file() else {}
    truth_graph=graph.get(TRUTH,{})
    truth_subscribers=sorted({r.get('node','') for r in truth_graph.get('subscribers',[])})
    truth_graph_isolated=bool(truth_graph.get('publishers') and truth_subscribers
                              and set(truth_subscribers)=={'rosbag2_recorder'})
    feedback_source=bool(pilot and all(r.get('feedback_source')==feedback for r in pilot))
    native_all=defaultdict(set)
    for _,msg in records[MAP_TOPIC]:
        t=ns(msg.header.stamp)
        if (t>0 and msg.header.frame_id==FRAME and msg.id=='ColorOcTree'
                and not msg.binary and msg.data and math.isfinite(msg.resolution) and msg.resolution>0):
            native_all[t].add((sha256(msg.data.tobytes()).hexdigest(),msg.resolution))
    native={t:h for t,h in native_all.items() if interval(t,handoff,stop)}
    grids=defaultdict(list)
    for _,msg in records[KNOWN_GRID_TOPIC]:
        g=grid_geometry(msg)
        if g is not None:
            grids[g['stamp_ns']].append(g)
    plans=defaultdict(list)
    for _,msg in records[PLAN_TOPIC]:
        parsed=plan_points(msg)
        if parsed is not None:
            plans[ns(msg.header.stamp)].append(parsed)
    # A known grid/plan can use the most recent sensor map from just before
    # handoff. Count live-map updates independently in the actual track window.
    linked_plans=sum(len(p) for t,p in plans.items() if t in native_all and t in grids)
    pair_ticks=[]
    cameras={}
    for topic in CAMERAS:
        dims=Counter()
        exact=set()
        for _,msg in records[topic]:
            t=ns(msg.header.stamp)
            if interval(t,handoff,stop):
                dims[f'{msg.width}x{msg.height}']+=1
                if ((msg.width,msg.height)==(1280,720)
                        and msg.header.frame_id=='bluerov2/camera_'+topic.split('/')[-2]):
                    exact.add(t)
        cameras[topic]=dict(dimensions=dict(dims),unique_720p_source_stamps=len(exact))
        pair_ticks.append(exact)
    paired=set.intersection(*pair_ticks)
    status=defaultdict(list)
    status_sources=Counter()
    for _,msg in records[STATUS]:
        a=json.loads(msg.data)
        if interval(a.get('source_ns') or -1,handoff,stop):
            status_sources[str(a.get('feedback_source'))]+=1
        status[a.get('source_ns')].append(a)
    poses={}
    for _,msg in records[POSE]:
        p=vec(msg.pose.pose.position)
        q=vec(msg.pose.pose.orientation,('x','y','z','w'))
        try:
            rpy=Rotation.from_quat(q).as_euler('xyz').tolist()
        except ValueError:
            continue
        v=msg.twist.twist
        poses[ns(msg.header.stamp)]=(p,(msg.header.frame_id,msg.child_frame_id),rpy,[*vec(v.linear),*vec(v.angular)])
    digests=defaultdict(set)
    for _,msg in records[TF_TOPIC]:
        for item in msg.transforms:
            if (item.header.frame_id,item.child_frame_id)==(FRAME,'stage3_odom'):
                transform=item.transform
                try:
                    rotation=Rotation.from_quat(vec(transform.rotation,('x','y','z','w')))
                except ValueError:
                    continue
                t=ns(item.header.stamp)
                digests[t].add(certificate_hash(rotation,vec(transform.translation)))
    tf_ticks=sorted(digests)
    leases=[]
    reasons=Counter()
    motion_sources=Counter()
    tracking_pairs=defaultdict(list)
    route_opinions=[]
    for _,msg in records[LEASE_TOPIC]:
        a=json.loads(msg.data)
        t,pose_t,map_t=a.get('issued_ns'),a.get('pose_source_ns'),a.get('map_source_ns')
        if not isinstance(t,int) or not interval(t,handoff,stop):
            continue
        leases.append(t)
        if a.get('map_provenance')!=PROVENANCE:
            reasons['wrong_map_provenance']+=1
            continue
        if (a.get('native_payload_sha256'),a.get('native_resolution_m')) not in native_all.get(map_t,()):
            reasons['native_snapshot_hash_or_resolution_missing']+=1
            continue
        routed=poses.get(pose_t)
        if routed is None or a.get('pose_ned_m')!=list(routed[0]):
            reasons['exact_pose_missing_or_mismatch']+=1
            continue
        if a.get('pose_attitude_rpy')!=routed[2] or a.get('pose_twist_frd')!=routed[3]:
            reasons['exact_pose_kinematics_missing_or_mismatch']+=1
            continue
        if not matches_transform(tf_ticks,digests,map_t,pose_t,a.get('tf_sha256')):
            reasons['native_map_gauge_missing_or_changed']+=1
            continue
        key=MapKey(map_t,FRAME,a.get('clock_map_id'),a.get('native_payload_sha256','')+':'+a.get('tf_sha256',''))
        if not any(live_input_rejection(t,key,LivePose(pose_t,routed[1],routed[0],s),MAX_MAP_AGE_NS) is None
                   for s in status.get(pose_t,())):
            reasons['exact_estimated_pose_admission_missing']+=1
            continue
        tracking_pairs[pose_t,map_t].append(t)
        motion_sources[str(a.get('motion_source'))]+=1
        if a.get('motion_source')=='known_nav2_route_advice':
            route_opinions.append(a)
    tracking=rows(run/'live_3d_actual_start.jsonl')
    samples=[r for r in pilot if r.get('event')=='live_bay_tracking_sample']
    route_opinions.sort(key=lambda a:a['issued_ns'])
    advice_ticks=[a['issued_ns'] for a in route_opinions]
    if route_opinions:
        association=f'exact current admitted {feedback} state and native map with eligible independent Nav2 advice'
        unmatched=sum(not control_sample_matches_advice(r,advice_ticks,route_opinions,poses,status,
                                                        native_all,tf_ticks,digests) for r in samples)
    else:
        association='exact command pose/map lease'
        unmatched=sum(not any(0<=r['source_ns']-t<=LEASE_AGE_NS
                              for t in tracking_pairs.get((r.get('source_pose_ns'),r.get('map_source_ns')),()))
                      for r in samples)
    for name in expected_contacts:
        contacts[name]+=0
    no_contact=bool(post_contact in topics and not any(contacts.values())
                    and not any(r.get('reason')=='scene_contact' for r in pilot))
    track=[]
    for _,msg in records[TRUTH]:
        t=ns(msg.header.stamp)
        p=vec(msg.pose.pose.position)
        v=vec(msg.twist.twist.linear)
        if (handoff is not None and stop is not None and interval(t,handoff,stop)
                and msg.header.frame_id=='world_ned'
                and msg.child_frame_id in ('bluerov2/odometry','bluerov2/base_link')
                and all(map(math.isfinite,(*p,*v)))):
            relative=tuple(a-b for a,b in zip(p,spawn))
            track.append((t,relative,math.sqrt(sum(x*x for x in v))))
    track=sorted({r[0]:r for r in track}.values())
    motion=score_motion(track,radius,goal_event,handoff,stop)
    checked_actuation=audit_actuation(run,feedback=feedback) if handoff is not None and stop is not None else None
    controller_hold=bool(goal_event and goal_event.get('map_provenance')==PROVENANCE
                         and goal_event.get('goal_hold_ns',0)>=10*NS)
    pass_flags=dict(
        same_run_720p_camera_and_live_native_maps=len(set(native)&paired)>=2,
        native_nav2_plan_on_known_grid=linked_plans>0,
        **{('exact_svin2_control_leases' if feedback=='svin2' else 'exact_fiducial_control_leases'):
                         bool(feedback_source and truth_graph_isolated and status_sources
                                       and set(status_sources)=={feedback}
                                       and leases and not reasons and samples and not unmatched),
        },
        actual_drove_around_post=bool(motion and motion['physically_side_routed']),
        actual_track_centers_inside_declared_basin=bool(motion and motion['every_truth_center_inside_declared_basin']),
        no_recorded_contact=no_contact,
        controller_terminal_hold_ge_10s=controller_hold,
        offline_complete_terminal_truth_window=bool(motion and motion['terminal_hold']['offline_complete_10s']),
        offline_truth_stayed_within_0p10_m_of_hold_start=bool(
            motion and motion['terminal_hold'].get('truth_stayed_within_0p10_m_of_hold_start')),
        offline_truth_stayed_at_declared_goal=bool(
            motion and motion['terminal_hold'].get('truth_stayed_at_declared_goal')),
        runner_success=bool(summary.get('completed') and terminal and terminal['event']=='run_finished'),
    )
    diagnostics = {}
    if case=='B1':
        flow = fixed_current_evidence(pilot,records,expected_current)
        station = station_evidence(pilot,goal_event,poses,status,native_all,tf_ticks,digests)
        diagnostics.update(fixed_current=flow,station_evidence=station,weak_current_demo=weak_current_demo)
        pass_flags.update(physical_current_confirmed_before_motion=flow['passed'],
                          independent_station_feedback_evidence=station['passed'],
                          both_raw_camera_topics_recorded=all(t in topics for t in RAW_IMAGES),
                          offline_actual_station_speed_within_limit=bool(motion and (
                              motion['terminal_hold'].get('truth_peak_speed_mps',math.inf)<=SETTLED_SPEED_MPS)))
        if feedback=='fusion':
            proof=surveyed_source_evidence(records,pilot,graph)
            pass_flags['fiducial_source_present_not_truth']=bool(proof['passed'] and truth_graph_isolated
                                                               and (run/'config_snapshot/b1-tag-board.json').is_file())
            diagnostics['estimator_source']=summary['estimator_source']
            diagnostics['surveyed_source_exact_reconciliation']=proof
    if plot is not None and motion:
        figure(plot,track,radius,motion,aligned_samples(track,poses,anchor),case=case,feedback=feedback)
    return dict(passed=all(pass_flags.values()),checks=pass_flags,run=run.name,
                case=case,
                scope='known simulated fixture integration only; live OctoMap is not the planning grid',
                map_provenance=PROVENANCE,feedback_source=summary['feedback_source'],
                truth_feedback_subscribers_from_graph=truth_subscribers,
                feedback_status_sources=dict(status_sources),camera_info=cameras,
                same_stamp_720p_stereo_camera_info_pairs=len(paired),
                raw_stereo_image_topics=[t for t in RAW_IMAGES if t in topics],light_recording=capture_cfg,
                native_coloroctree_update_stamps=len(native),
                native_coloroctree_stamps_with_same_stamp_720p_pair=len(set(native)&paired),
                declared_known_grid_stamps=len(grids),nav2_candidate_paths=sum(map(len,plans.values())),
                exact_stamped_known_grid_and_native_map_plan_links=linked_plans,
                **{('exact_svin2_leases' if feedback=='svin2' else 'exact_fiducial_leases'):
                   len(leases)-sum(reasons.values())},total_leases=len(leases),
                rejected_lease_evidence=dict(reasons),motion_sources=dict(motion_sources),
                tracking_samples=len(samples),tracking_sample_association=association,
                tracking_samples_without_required_evidence=unmatched,
                planner_results=dict(Counter((r.get('nav2_status') or r.get('result','unknown'))
                                             for r in tracking if r.get('kind') in
                                             ('tracking_job_completed','tracking_job_failed'))),
                contacts={k:contacts[k] for k in sorted(expected_contacts|contacts.keys())},
                missing_contact_topics=sorted(expected_contacts-topics),terminal_event=terminal,
                physical_truth=motion,estimate_vs_truth_at_startup_alignment=estimate_alignment(track,poses,anchor),
                controller_stop_intervals=stop_intervals(pilot,handoff,stop),actuation_audit=checked_actuation,
                **diagnostics)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--case',choices=('B0','B1','T5'),default='B0',help='expected case in the sealed configuration')
    parser.add_argument('--b1-fiducial-aid',action='store_true',help='score the separately labelled B1 surveyed landmark comparison')
    parser.add_argument('--b1-weak-current-demo',action='store_true',help='score the labelled weak-flow demo, not canonical B1')
    parser.add_argument('--out',type=Path,help='write a new JSON report instead of stdout')
    parser.add_argument('--plot',type=Path,help='write physical top view as a new PNG')
    args=parser.parse_args()
    if any(p.exists() for p in (args.out,args.plot) if p is not None):
        parser.error('refusing to overwrite existing evidence')
    if args.out and args.plot and args.out.resolve()==args.plot.resolve():
        parser.error('JSON and plot output must differ')
    if args.b1_fiducial_aid and args.case!='B1':
        parser.error('surveyed fiducial feedback is a separate B1 comparison')
    if args.b1_weak_current_demo and not args.b1_fiducial_aid:
        parser.error('the weak-flow demo uses the separately labelled surveyed estimate')
    os.environ['STAGE3_B1_FIDUCIAL_AID']='1' if args.b1_fiducial_aid else '0'
    report=audit(args.run,args.plot,case=args.case,feedback='fusion' if args.b1_fiducial_aid else 'svin2',
                 weak_current_demo=args.b1_weak_current_demo)
    content=json.dumps(report,indent=2,allow_nan=False)+'\n'
    if args.out:
        with args.out.open('x') as f:
            f.write(content)
    else:
        print(content,end='')
    return int(not report['passed'])


if __name__=='__main__':
    raise SystemExit(main())
