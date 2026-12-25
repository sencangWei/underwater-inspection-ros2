"""Check native-map cadence and endpoint certificates in sealed B0 replays."""

import argparse
from bisect import bisect_left
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory

import numpy as np
from nav_msgs.msg import Odometry
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools/export'))
from export_b0_octomap_3d import map_stamp
from local_mapping_odom import source_ns
from probe_live_bay_3d import (ENDPOINTS, MAP, ODOM, PRIVATE_TF, decode_volume,
                               stable_alignment)
from project_guarded_native_b0 import RUNTIME, bag_parts, compile_decoder, open_bag_part
from run_b0_rtab_rate_replay import PLAY_TOPICS
from run_native_3d_plan import CLEARANCE_M, FLIP, CertifiedSpace, query


NS = 1_000_000_000


def replay_rows(bag):
    messages, transforms, poses = [], {}, {}
    wanted = (MAP, ODOM, PRIVATE_TF)
    sql = ('SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
           'WHERE t.name IN (?,?,?) ORDER BY m.id')
    for part in bag_parts(bag):
        with open_bag_part(part) as db:
            for topic, raw in db.execute(sql,wanted):
                if topic == MAP:
                    msg = deserialize_message(raw,Octomap)
                    if msg.data:
                        messages.append((map_stamp(msg),msg))
                elif topic == ODOM:
                    msg = deserialize_message(raw,Odometry)
                    p = msg.pose.pose.position
                    if (msg.header.frame_id,msg.child_frame_id)!=('stage3_odom','stage3_base_link'):
                        raise ValueError('unexpected provisional odometry frames')
                    poses[source_ns(msg.header.stamp)] = (p.x,p.y,p.z)
                elif topic == PRIVATE_TF:
                    for item in deserialize_message(raw,TFMessage).transforms:
                        if (item.header.frame_id,item.child_frame_id)==('stage3_map','stage3_odom'):
                            q,p = item.transform.rotation,item.transform.translation
                            transforms[source_ns(item.header.stamp)] = (
                                Rotation.from_quat([q.x,q.y,q.z,q.w]),np.array([p.x,p.y,p.z]))
    return messages, transforms, poses


def audit(run,decoder):
    meta = json.loads((run/'run_metadata.json').read_text())
    if not (meta.get('completed') and meta['octomap_3d'] and meta['octomap_raytrace']
            and set(meta['playback_topics'])==set(PLAY_TOPICS)
            and (run/'derived/metadata.yaml').is_file()):
        raise ValueError('expected a sealed native-map replay with estimated inputs only')
    events = {row['event']:row['source_ns'] for line in (run/'pilot.jsonl').read_text().splitlines()
              if (row := json.loads(line))['event'] in ('task_started','task_finished','run_finished')}
    start, finish, end = (events[x] for x in ('task_started','task_finished','run_finished'))
    maps, transforms, poses = replay_rows(run/'derived')
    if not maps or not poses:
        raise ValueError('missing map or replayed odometry')
    stamps = sorted({t for t,_ in maps if t<=end})
    if len(stamps)<2 or stamps[-1]<start:
        raise ValueError('not enough native maps in the recorded task window')
    tail_start, gap_start = bisect_left(stamps,finish), bisect_left(stamps,start)
    cadence = [*([stamps[gap_start-1]] if gap_start else []),*stamps[gap_start:],end]
    rows = []
    for tick, msg in sorted(maps,key=lambda x:x[0]):
        if not finish-8*NS<=tick<=end:
            continue
        aligned = stable_alignment(transforms,tick)
        row = dict(source_ns=tick, source_task_s=(tick-start)/NS, exact_odom_stamp=tick in poses,
                   digest=sha256(msg.data.tobytes()).hexdigest(), stable_tf=aligned is not None)
        if aligned is not None:
            rot, trans, _ = aligned
            native = decode_volume(decoder,msg,binary=True)
            cert = CertifiedSpace(native,CLEARANCE_M)
            a,b = (FLIP*(rot.apply(FLIP*np.asarray(p))+trans) for p in ENDPOINTS)
            planned = query(native,a,b,cert=cert)
            row.update({k:planned[k] for k in ('start_certified','goal_certified','result','length_m')})
            if tick in poses:
                estimate = FLIP*(rot.apply(poses[tick])+trans)
                actual = query(native,estimate,b,cert=cert)
                row.update(estimated_start_certified=actual['start_certified'],
                           estimated_start_result=actual['result'])
        rows.append(row)
    tail_digests = {row['digest'] for row in rows if row['source_ns']>=finish}
    return dict(preset=meta['preset'],raw_source_sha256=meta['source_sha256'],
                source_task_s=(finish-start)/NS,source_tail_s=(end-finish)/NS,
                map_messages=len(maps), map_exact_odom_stamp=sum(tick in poses for tick,_ in maps),
                map_source_gaps_s=dict(median=median((b-a)/NS for a,b in zip(stamps,stamps[1:])),
                                       max_since_task_started=max((b-a)/NS for a,b in zip(cadence,cadence[1:]))),
                last_map_age_at_run_end_s=(end-stamps[-1])/NS,
                maps_after_survey=len(stamps)-tail_start, distinct_tail_payloads=len(tail_digests),
                clearance_m=CLEARANCE_M,window_evaluations=rows)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('baseline', type=Path)
    cli.add_argument('candidate', type=Path)
    args = cli.parse_args()
    with TemporaryDirectory(prefix='b0-latest-observation-audit-') as temp:
        path=Path(temp)
        with (path/'build.log').open('x') as log:
            decoder = compile_decoder(path,RUNTIME,log)
        before,after=(audit(run,decoder) for run in (args.baseline,args.candidate))
    if before['raw_source_sha256'] != after['raw_source_sha256']:
        raise ValueError('replays used different source data')
    print(json.dumps(dict(scope='sealed same-input replay, no truth or route tracking', baseline=before,
                          candidate=after),indent=2,allow_nan=False))


if __name__=='__main__':
    main()
