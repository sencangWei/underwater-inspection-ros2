"""Read a stopped live-bay recording and audit guidance, wrench and thrust."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
from contextlib import closing
import json
from math import dist, hypot, isfinite
from pathlib import Path
import sqlite3
import sys

import numpy as np

from online_bay_tracking import LEASE_AGE_NS, LEASE_TOPIC


WRENCH='/bluerov2/thruster_manager/input_stamped'
THRUST='/bluerov2/thrusters_state'
PWM='/bluerov2/setpoint/pwm'
TRUTH='/bluerov2/odometry'
POSE='/stage2/feedback/odometry'
DEPTH='/stage2/feedback/depth'
RAW_IMAGES=('/bluerov2/stereo/left/image_color','/bluerov2/stereo/right/image_color')
NS=1_000_000_000


def source_ns(msg):
    s=msg.header.stamp
    return s.sec*NS+s.nanosec


def read_stopped_bag(run):
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import FluidPressure
    from std_msgs.msg import Float64MultiArray, String
    from stonefish_ros2.msg import ThrusterState

    summary=json.loads((run/'summary.json').read_text())
    files=sorted((run/'raw').glob('*.db3'))
    if not files or summary['process_exit'].get('bag')!=0 or not (run/'raw/metadata.yaml').is_file():
        raise ValueError('expected a stopped, sealed bag; do not open a live SQLite recorder')
    streams={LEASE_TOPIC:String,WRENCH:WrenchStamped,THRUST:ThrusterState,PWM:Float64MultiArray,
             POSE:Odometry,TRUTH:Odometry,DEPTH:FluidPressure}
    values=defaultdict(list)
    all_topics=set()
    for path in files:
        with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True,timeout=1)) as db:
            ids=dict(db.execute('SELECT name,id FROM topics'))
            all_topics.update(ids)
            wanted={ids[t]:t for t in streams.keys()&ids.keys()}
            select=','.join('?' for _ in wanted)
            for tid,recorded,data in db.execute(
                    f'SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ({select})',tuple(wanted)):
                t=wanted[tid]
                values[t].append((recorded,deserialize_message(data,streams[t])))
    return summary,all_topics,values


def last_before(rows, stamps, now, max_age_ns):
    i=bisect_right(stamps,now)-1
    return rows[i] if i>=0 and now-stamps[i]<=max_age_ns else None


def audit(run, *, feedback='svin2'):
    summary,topics,values=read_stopped_bag(run)
    pilot=[json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    start=next(row['source_ns'] for row in pilot if row['event']=='task_started')
    handoff=next(row['source_ns'] for row in pilot if row['event']=='task_finished')
    end=next(row['source_ns'] for row in reversed(pilot) if row['event'] in ('run_finished','run_failed'))
    eligible=feedback=='svin2' or (feedback=='fusion' and summary.get('case')=='B1'
                                  and summary.get('estimator_source')=='b1_surveyed_apriltag_stereo')
    if not eligible or summary['feedback_source']!=feedback or any(r['feedback_source']!=feedback for r in pilot) or end<handoff:
        raise ValueError('expected one estimated-feedback bay run with completed survey handoff')
    started=[r for r in pilot if r['event']=='live_bay_tracking_started']
    samples=[r for r in pilot if r['event']=='live_bay_tracking_sample']
    stops=Counter(r['reason'] for r in pilot if r['event']=='live_bay_tracking_stop')
    goals=[r for r in pilot if r['event']=='live_bay_goal_reached']
    guidance=sorted(((j['issued_ns'],j) for _,m in values[LEASE_TOPIC]
                     if handoff<=(j:=json.loads(m.data))['issued_ns']<=end),key=lambda row: row[0])
    gstamps=[s for s,_ in guidance]
    published=sorted((source_ns(m),m.wrench.force.x,m.wrench.force.y) for _,m in values[WRENCH]
                     if handoff<source_ns(m)<=end)
    xy=[r for r in published if hypot(*r[1:])>1e-6]
    associated=sum(last_before(guidance,gstamps,t,LEASE_AGE_NS) is not None for t,*_ in xy)
    used={(r['source_pose_ns'],r['map_source_ns']) for r in samples}
    possible={(r['pose_source_ns'],r['map_source_ns']) for _,r in guidance}
    # Thruster state is a measured output. In this rendered lane its header is
    # a ROS source-clock publication stamp, not native physics integration time.
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'stage1/bridge'))
    from wake_node import thruster_geometry
    _,axes=thruster_geometry(run/'config_snapshot/robot.scn')
    thrust=[]
    for _,msg in values[THRUST]:
        t=source_ns(msg)
        if not handoff<t<=end:
            continue
        if msg.header.frame_id!='bluerov2' or len(msg.thrust)!=8 or not all(isfinite(x) for x in msg.thrust):
            continue
        force=np.asarray(msg.thrust)@axes[:,:2]
        thrust.append((t,*force.tolist()))
    ct=[r[0] for r in xy]
    directional=[]
    for t,x,y in thrust:
        candidate=last_before(xy,ct,t,150_000_000)
        if candidate and hypot(x,y)>.02:
            directional.append(x*candidate[1]+y*candidate[2]>0.)

    def motion(topic):
        points=sorted((source_ns(m),tuple(getattr(m.pose.pose.position,a) for a in ('x','y','z')))
                      for _,m in values[topic] if handoff<=source_ns(m)<=end)
        if not points:
            return None
        a,b=points[0][1],points[-1][1]
        return dict(first_ned_m=a,last_ned_m=b,displacement_m=dist(a,b),
                    displacement_xy_m=dist(a[:2],b[:2]),samples=len(points))

    light=(run/'config_snapshot/tracking_recording_scope.json').is_file()
    import yaml

    condition=yaml.safe_load((run/'config_snapshot/condition.yaml').read_text())
    density=float(condition.get('water_density_kg_m3',1031.))
    depth_latch=next((r['depth_hold_m'] for r in pilot if r['event']=='live_bay_tracking_stop'
                      and r.get('depth_hold_m') is not None),None)
    depths=sorted((source_ns(m),m.fluid_pressure/(density*9.81)) for _,m in values[DEPTH]
                  if handoff<=source_ns(m)<=end and m.header.frame_id=='bluerov2/pressure'
                  and isfinite(m.fluid_pressure) and m.fluid_pressure>0.)
    measured=([row[1] for row in depths])
    depth_report=(dict(samples=len(depths),first_m=measured[0],final_m=measured[-1],
                       min_m=min(measured),max_m=max(measured),latched_m=depth_latch,
                       max_abs_from_latch_m=max(abs(d-depth_latch) for d in measured) if depth_latch is not None else None)
                  if measured else None)
    return dict(run=run.name,
                scope='live simulation; source-stamp proximity alone does not establish receipt timing',
                light_recording=light,raw_stereo_recorded=[t for t in RAW_IMAGES if t in topics],
                handoff_task_s=(handoff-start)/NS,post_survey_s=(end-handoff)/NS,
                terminal_event=pilot[-1],route_goal_observed=bool(goals),runner_completed=summary['completed'],
                stops=dict(stops),guidance_messages=len(guidance),tracking_started=len(started),
                tracking_samples=len(samples),tracking_sample_map_pose_pairs_with_no_lease=len(used-possible),
                post_handoff_wrenches=len(published),nonzero_horizontal_wrenches=len(xy),
                nonzero_horizontal_wrenches_with_eligible_source_time_lease=associated,
                post_handoff_measured_thrust_samples=len(thrust),
                measurable_force_with_recent_nonzero_wrench_direction_matches=sum(directional),
                measurable_force_with_recent_nonzero_wrench_samples=len(directional),
                peak_commanded_xy_n=max((hypot(x,y) for _,x,y in published),default=0.),
                peak_measured_xy_n=max((hypot(x,y) for _,x,y in thrust),default=0.),
                independent_bar30_depth=depth_report,estimated_pose=motion(POSE),
                truth_only_for_offline_comparison=motion(TRUTH))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    options=parser.parse_args()
    print(json.dumps(audit(options.run),indent=2,allow_nan=False))
