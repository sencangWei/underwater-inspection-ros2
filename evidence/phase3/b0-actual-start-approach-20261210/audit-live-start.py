"""Confirm the current start and native path input are in the original ROS bag."""

import argparse
from collections import Counter
from hashlib import sha256
import json
from math import dist
from pathlib import Path
import sqlite3

from nav_msgs.msg import Odometry
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message


def read_rows(bag, topic, message_type):
    match = 'SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=?'
    return (deserialize_message(row[0], message_type) for row in bag.execute(match, (topic,)))


def source_ns(message):
    return message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec


def audit(run):
    names = ('live_3d_actual_start.jsonl', 'live_3d_queries.jsonl')
    logs = {f: [json.loads(row) for row in (run/f).read_text().splitlines()] for f in names}
    all_maps, poses = set(), {}
    for db3 in sorted((run/'raw').glob('*.db3')):
        with sqlite3.connect(db3.resolve().as_uri()+'?mode=ro', uri=True) as bag:
            for message in read_rows(bag, '/stage3/map/octomap_full', Octomap):
                if message.id=='ColorOcTree' and not message.binary and message.data:
                    all_maps.add((source_ns(message), sha256(message.data.tobytes()).hexdigest()))
            for message in read_rows(bag, '/stage2/feedback/odometry', Odometry):
                p = message.pose.pose.position
                poses[source_ns(message)] = (p.x, p.y, p.z)
    if not all_maps or not poses:
        raise ValueError('missing original map or routed odometry')
    out = {'run': run.name, 'native_map_unique_stamp_and_hash': len(all_maps), 'logs': {}}
    for name, rows in logs.items():
        counts, planned = Counter(), []
        for row in rows:
            if row.get('published_commands') is not False:
                raise ValueError('query must remain read-only')
            if row['kind']!='live_map_query':
                counts['reject:'+row.get('reason','unknown')] += 1
                continue
            if (row['source_stamp_ns'],row['native_payload_sha256']) not in all_maps or row['truth_in_map']:
                raise ValueError('query did not use the original no-truth map payload')
            result = row['three_d']
            counts[result['result']] += 1
            if (pose_ns := row.get('query_start_pose_source_ns')) is not None:
                endpoint = row['query_endpoints_local_ned_m'][0]
                if (pose_ns not in poses or dist(poses[pose_ns],endpoint)>1e-9
                        or not 0<=row['query_dispatched_source_ns']-pose_ns<=250_000_000
                        or row['authorized_for_control'] is not False):
                    raise ValueError('start not from contemporaneous original routed odometry')
            if result['result']=='planned':
                if not result['all_segments_certified'] or row['clearance_m'] != 0.55:
                    raise ValueError('expected original certified clearance')
                planned.append(dict(task_s=(row['query_dispatched_source_ns']-row['task_started_source_ns'])/1e9,
                                    map_stamp_ns=row['source_stamp_ns'], pose_stamp_ns=pose_ns,
                                    start_ned_m=row['path_local_ned_m'][0],
                                    length_m=result['length_m'],
                                    fixed_depth_result=row['fixed_depth']['result']))
        out['logs'][name] = dict(counts=dict(counts), planned=planned)
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run.resolve()), indent=2, allow_nan=False))
