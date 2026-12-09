"""After shutdown, verify physical obstacle crossing and inspect actual capped Nav2 decisions."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from run_b0_capped_pipeline import DYNAMIC_SOURCE, DYNAMIC_OFFSETS
from run_b0_costmap_replay import ns, path_contacts
from run_b0_dynamic_trial import OBSTACLE_TRUTH


def score(replay):
    report = json.loads((replay/'summary.json').read_text())
    source = Path(report['source'])
    if (source.name != DYNAMIC_SOURCE or report.get('feedback_source') != 'svin2'
            or report.get('actuator_authority') is not False
            or not report.get('completed')
            or any(c!=0 for c in report['process_exit'].values())):
        raise ValueError('requires completed estimate-only capped dynamic replay after shutdown')
    if not all(name in report['requests'] for name,_ in DYNAMIC_OFFSETS):
        raise ValueError('requires both dynamic action results')
    bag, = (source/'raw').glob('*.db3')
    with closing(sqlite3.connect(bag.resolve().as_uri()+'?mode=ro',uri=True)) as c:
        poses = []
        for raw, in c.execute('SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=?',
                              (OBSTACLE_TRUTH,)):
            pose = deserialize_message(raw,Odometry)
            if (pose.header.frame_id,pose.child_frame_id) != ('world_ned','moving_obstacle'):
                raise ValueError('unexpected evaluation pose frame')
            p = pose.pose.pose.position
            poses.append((ns(pose.header.stamp),(p.x,p.y,p.z)))
    if not poses:
        raise ValueError('missing obstacle evaluation poses in frozen capture')
    result = {}
    for name,offset in DYNAMIC_OFFSETS:
        row = report['requests'][name]
        tick = row['request_source_ns']
        truth_tick,position = min(poses,key=lambda p: abs(tick-p[0]))
        if abs(truth_tick-tick)>50_000_000 or abs(report['task_ns'][0]+offset-tick)>50_000_000:
            raise ValueError(f'mismatched physical crossing or planning time for {name}')
        result[name] = dict(truth_world_ned=position,truth_source_ns=truth_tick,**row)
    b,a = result['before'],result['after']
    pre,post = b['truth_world_ned'],a['truth_world_ned']
    if not (post[1]-pre[1] >= 1. and pre[1]<-.6 and abs(post[1])<=.15):
        raise ValueError('requests did not bracket the intended physical crossing')
    final = json.loads((replay/'costmap_after.json').read_text())
    contacts = path_contacts(final['grid'],final['values'],b['path'])
    lethal = sum(f == 254 and p is not None and p != 254
                 for p,f in zip(b['central_crossing_costs'],a['central_crossing_costs']))
    safe_after = a['action_accepted'] and (a['recommendation']=='STOP' or
                 bool(a['path']) and not any(check['count'] for check in a['grid_checks']))
    return dict(source=str(source),cap_replay=str(replay),feedback='svin2',actuator_authority=False,
                scope='frozen dynamic B0 replay, truth only read offline after ROS shutdown',
                requests=result,physical_lateral_motion_m=post[1]-pre[1],new_lethal_crossing_samples=lethal,
                prior_path_contacts=contacts,observed_dynamic_response=bool(safe_after and lethal),
                path_then_blocked=bool(safe_after and b['recommendation']=='DISPLAY_PATH' and contacts['count']),
                rate_floor_met=report['rate_floor_met'],
                source_costmap_hz=report['changed_costmap_hz_source'],wall_costmap_hz=report['changed_costmap_hz_wall'])


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('replay',type=lambda s:Path(s).resolve())
    args = cli.parse_args()
    data = score(args.replay)
    with (args.replay/'dynamic_audit.json').open('x') as f:
        json.dump(data,f,indent=2)
        f.write('\n')
    print(json.dumps({k:v for k,v in data.items() if k!='requests'},indent=2))
