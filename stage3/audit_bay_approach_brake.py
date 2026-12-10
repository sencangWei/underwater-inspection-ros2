"""Score scripted B0 entrance braking from original source-stamped bags."""

import argparse
import csv
import json
from math import cos, sin
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation

from pipe_functional_bay import BAY_OBSERVED_START_KNOTS, BAY_SECONDS


NS = 1_000_000_000


def series(bag, topic, message_type, values):
    from rclpy.serialization import deserialize_message

    query = ('SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
             'WHERE t.name=? ORDER BY m.id')
    output = {}
    for (payload,) in bag.execute(query,(topic,)):
        msg = deserialize_message(payload,message_type)
        header = msg.header.stamp
        tick = header.sec*NS+header.nanosec
        output[tick] = values(msg)
    return output


def odometry(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    v = msg.twist.twist.linear
    return p.x,p.y,v.x,v.y,Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]


def evaluate(run, csv_path=None):
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry

    result = json.loads((run/'summary.json').read_text())
    events = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    start = next(row for row in events if row['event']=='task_started')
    stop = next(row for row in events if row['event'] in ('run_failed','task_finished'))
    first, last = start['source_ns'],stop['source_ns']
    if result['feedback_source']!='svin2' or not result['capture_complete']:
        raise ValueError('expected a sealed SVIn2-driven trial')

    channels = {'truth':{},'estimated':{},'force':{}}
    for path in sorted((run/'raw').glob('*.db3')):
        with sqlite3.connect(path.as_uri()+'?mode=ro',uri=True) as db:
            channels['truth'].update(series(db,'/bluerov2/odometry',Odometry,odometry))
            channels['estimated'].update(series(db,'/stage2/feedback/odometry',Odometry,odometry))
            channels['force'].update(series(db,'/bluerov2/thruster_manager/input_stamped', WrenchStamped,
                                            lambda m: (m.wrench.force.x,m.wrench.force.y)))
    truth_start = min(channels['truth'],key=lambda tick: abs(tick-first))
    if abs(truth_start-first)>25_000_000:
        raise ValueError('no sufficiently close truth sample for evaluation-only origin')
    target_x = float(BAY_OBSERVED_START_KNOTS[-1,1])
    traces = {}
    for kind, origin, heading in (('truth',channels['truth'][truth_start][:2],channels['truth'][truth_start][-1]),
                                  ('estimated',start['anchor'][:2],start['anchor'][3])):
        traces[kind] = []
        direction = np.array([cos(heading),sin(heading)])
        for source_ns, (x,y,vx,vy,yaw) in sorted(channels[kind].items()):
            t = (source_ns-first)/NS
            if t < BAY_SECONDS or source_ns > last:
                continue
            projected = float(direction@(np.array([x,y])-origin))
            speed = vx*cos(heading-yaw)+vy*sin(heading-yaw)
            traces[kind].append((t,projected,speed))
        if not traces[kind]:
            raise ValueError(f'no {kind} evidence during the approach')

    arms = {}
    for kind, rows in traces.items():
        peak = max(rows,key=lambda row: row[1])
        arms[kind] = dict(peak_forward_m=peak[1],peak_forward_task_s=peak[0],
                          overshoot_m=max(0.,peak[1]-target_x),last_forward_m=rows[-1][1],
                          last_forward_speed_mps=rows[-1][2],max_forward_speed_mps=max(r[2] for r in rows),
                          sample_count=len(rows))
    brake = [e for e in events if e['event']=='survey_approach_brake']
    first_active = next((e for e in brake if e['forward_applied_n']<-.05
                         and e['forward_nominal_n']>=0.),None)
    force_rows = sum(first+BAY_SECONDS*NS<=t<=last for t in channels['force'])
    if not force_rows:
        raise ValueError('no recorded approach wrench')
    if csv_path is not None:
        with csv_path.open('x',newline='') as output:
            writer = csv.writer(output)
            writer.writerow(('source','task_s','forward_m','forward_speed_mps'))
            for kind, rows in traces.items():
                writer.writerows((kind,*row) for row in rows)
    return dict(run=run.name,feedback_source='svin2',truth_role='offline evaluation only',
                completed=result['completed'],stop=stop,target_forward_m=target_x,
                metrics=arms,approach_wrench_samples=force_rows,guard_diagnostic_samples=len(brake),
                first_reverse_instead_of_forward=first_active)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    ap.add_argument('--series-csv',type=Path)
    args = ap.parse_args()
    print(json.dumps(evaluate(args.run.resolve(),args.series_csv),indent=2,allow_nan=False))
