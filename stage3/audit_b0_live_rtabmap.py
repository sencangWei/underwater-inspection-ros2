"""Audit one live B0 mapping capture against the same source-clock task window."""

import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct

from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.serialization import deserialize_message
from rtabmap_msgs.msg import Info
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from local_mapping_odom import admitted_stamp, source_ns


RAW_LEFT = '/bluerov2/stereo/left/image_color'
RAW_RIGHT = '/bluerov2/stereo/right/image_color'
POSE = '/stage3/provisional/odometry'
STATUS = '/stage2/feedback/status'
GRID = '/stage3/map/octomap_grid'
INFO = '/stage3/map/info'
PRIVATE_TF = '/stage3/live_tf'
PRIVATE_STATIC = '/stage3/live_tf_static'
NS = 1_000_000_000


def rows(db, topic, header_only=False):
    column = 'substr(data,1,12)' if header_only else 'data'
    sql = f'SELECT timestamp,{column} FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY timestamp'
    yield from db.execute(sql,(topic,))


def cdr_source_tick(data):
    endian = {b'\0\0': '>', b'\0\1': '<'}[data[:2]]
    sec, nano = struct.unpack_from(endian+'iI',data,4)
    if sec<0 or nano>=NS:
        raise ValueError('invalid ROS sample time')
    return sec*NS+nano


def stamp_log(db, topic, lo, hi):
    result = {}
    regressions = duplicates = 0
    prior = -1
    for wall, buf in rows(db,topic,header_only=True):
        t = cdr_source_tick(buf)
        if lo<=t<=hi:
            regressions += t<prior
            duplicates += t in result
            result.setdefault(t,wall)
            prior=t
    return result,dict(source_regressions=regressions,duplicates=duplicates)


def stage_rates(values, source_span_s, wall_span_s):
    source = np.array(sorted(values),dtype=np.int64)
    gaps = np.diff(source)/1e6
    return dict(unique=len(source), task_source_hz=len(source)/source_span_s, task_wall_hz=len(source)/wall_span_s,
                median_source_gap_ms=float(np.median(gaps)) if gaps.size else None,
                max_source_gap_ms=float(np.max(gaps)) if gaps.size else None)


def stat_ms(values):
    return dict(n=len(values), median_ms=float(np.median(values)), p95_ms=float(np.percentile(values,95)),
                max_ms=float(np.max(values))) if len(values) else dict(n=0)


def clock_window(db, lo, hi):
    ticks=[]
    receipts=[]
    regressions=0
    last=0
    for wall,buf in rows(db,'/clock',header_only=True):
        t=cdr_source_tick(buf)
        if t<=0:
            continue
        if last and t<last:
            regressions+=1
        if t>last:
            ticks.append(t)
            receipts.append(wall)
            last=t
    if len(ticks)<2 or not ticks[0]<=lo<hi<=ticks[-1]:
        raise ValueError('recorded source clock does not cover this task window')
    tx=np.array(ticks,dtype=np.int64)
    rx=np.array(receipts,dtype=np.int64)
    cuts=np.interp([lo-tx[0],hi-tx[0]],tx-tx[0],rx-rx[0])
    wall_span=float((cuts[1]-cuts[0])/NS)
    if wall_span<=0:
        raise ValueError('recording wall clock did not advance')
    active=rx[(tx>=lo)&(tx<=hi)]
    return wall_span,dict(regressions=regressions, mapped_sim_seconds_per_wall_second=(hi-lo)/NS/wall_span,
                          max_interreceipt_wall_ms=float(np.max(np.diff(active))/1e6) if len(active)>=2 else None)


def task_window(run):
    events=[json.loads(x) for x in (run/'pilot.jsonl').read_text().splitlines()]
    lo=next(e['source_ns'] for e in events if e['event']=='task_started')
    terminal=next(e for e in events if e['event'] in ('task_finished','run_failed') and e['source_ns']>lo)
    return lo,terminal['source_ns'],terminal,events


def fault_windows(events,lo,hi):
    spans=[]
    start=None
    for e in events:
        t=e.get('source_ns',0)
        if not lo<=t<=hi:
            continue
        if e['event']=='tracking_loss' and start is None:
            start=t
        if e['event']=='tracking_resumed' and start is not None:
            spans.append((start,t))
            start=None
    if start is not None:
        spans.append((start,hi))
    return spans


def digest_grid(m):
    p=m.info.origin.position
    q=m.info.origin.orientation
    basis=struct.pack('<2I8d',m.info.width,m.info.height,m.info.resolution,p.x,p.y,p.z,q.x,q.y,q.z,q.w)
    return sha256(basis+bytes(np.asarray(m.data,dtype=np.int8))).hexdigest()


def input_audit(db, lo, hi, src_s, wall_s):
    ticks={}
    counters={}
    topics=(RAW_LEFT,RAW_RIGHT,'/bluerov2/stereo/left/camera_info','/bluerov2/stereo/right/camera_info',
            '/stage3/stereo/left/camera_info','/stage3/stereo/right/camera_info','/stage2/feedback/odometry',POSE)
    for topic in topics:
        ticks[topic], counters[topic] = stamp_log(db,topic,lo,hi)
    exact_raw=set(ticks[RAW_LEFT])&set(ticks[RAW_RIGHT])
    stage3_pairs=set(ticks[topics[4]])&set(ticks[topics[5]])
    raw_calibrated=exact_raw&set(ticks[topics[2]])&set(ticks[topics[3]])
    flags=set()
    for _,buf in rows(db,STATUS):
        item=json.loads(deserialize_message(buf,String).data)
        t=admitted_stamp(item)
        if t is not None and lo<=t<=hi:
            flags.add(t)
    admitted=set(ticks[POSE]) & set(ticks['/stage2/feedback/odometry']) & flags
    raw_receipt={t:max(ticks[RAW_LEFT][t],ticks[RAW_RIGHT][t]) for t in exact_raw}
    metrics={topic:{**stage_rates(ticks[topic],src_s,wall_s),**counter} for topic,counter in counters.items()}
    return metrics,exact_raw,raw_calibrated,stage3_pairs,admitted,raw_receipt,ticks


def map_audit(db,lo,hi,src_s,wall_s,raw_receipt,admitted,spans):
    grids={}
    changed={}
    info={}
    grid_frames=Counter()
    callbacks=0
    prev=None
    loops=[]
    for wall,b in rows(db,GRID):
        msg=deserialize_message(b,OccupancyGrid)
        tick=source_ns(msg.header.stamp)
        if not lo<=tick<=hi:
            continue
        callbacks+=1
        grid_frames[msg.header.frame_id]+=1
        grids.setdefault(tick,wall)
        signature=digest_grid(msg)
        if signature!=prev:
            changed.setdefault(tick,wall)
            prev=signature
    for wall,b in rows(db,INFO):
        msg=deserialize_message(b,Info)
        tick=source_ns(msg.header.stamp)
        if lo<=tick<=hi:
            info.setdefault(tick,wall)
            if msg.loop_closure_id>0:
                loops.append((tick,msg.ref_id,msg.loop_closure_id))
    same_stereo=[(value-raw_receipt[t])/1e6 for t,value in info.items() if t in raw_receipt]
    same_stereo_grid=[(value-raw_receipt[t])/1e6 for t,value in grids.items() if t in raw_receipt]
    info_invalid=sorted(set(info)-admitted)
    unpaired_grids=sorted(set(grids)-admitted)
    stamps_in_pause=sorted(t for t in info if any(a<t<b for a,b in spans))
    return dict(info=stage_rates(info,src_s,wall_s),grid=stage_rates(grids,src_s,wall_s),
                content_changed_grid=stage_rates(changed,src_s,wall_s), grid_callbacks=callbacks,
                grid_frames=dict(grid_frames), exploratory_loop_reports=loops,
                info_without_admitted_exact_pose=info_invalid,grid_without_admitted_exact_pose=unpaired_grids,
                info_source_ticks_during_pilot_pause=stamps_in_pause,
                pair_to_info_bag_wall=stat_ms(same_stereo),pair_to_grid_bag_wall=stat_ms(same_stereo_grid))


def tf_audit(db):
    fields={}
    for topic in (PRIVATE_TF,PRIVATE_STATIC,'/tf'):
        edges=Counter()
        for _,buf in rows(db,topic):
            msg=deserialize_message(buf,TFMessage)
            edges.update((x.header.frame_id,x.child_frame_id) for x in msg.transforms)
        fields[topic]=[{ 'parent':p, 'child':c, 'messages':n} for (p,c),n in sorted(edges.items())]
    clean=all(not v['parent'].startswith('world') and not v['child'].startswith('world')
              for t in (PRIVATE_TF,PRIVATE_STATIC) for v in fields[t])
    return dict(private_tf_present=bool(fields[PRIVATE_TF]),private_static_present=bool(fields[PRIVATE_STATIC]),
                private_tf_has_no_world_edges=clean,edges=fields)


def audit(run, output):
    lo,hi,terminal,events=task_window(run)
    spans=fault_windows(events,lo,hi)
    src_s=(hi-lo)/NS
    (bag,)=(run/'raw').glob('*.db3')
    with sqlite3.connect(f'{bag.as_uri()}?mode=ro',uri=True) as db:
        wall_s, clock=clock_window(db,lo,hi)
        metrics,raw,raw_cal,stage3_pairs,admitted,receipt,ticks=input_audit(db,lo,hi,src_s,wall_s)
        mapping=map_audit(db,lo,hi,src_s,wall_s,receipt,admitted,spans)
        tf=tf_audit(db)
    summary=dict(run=run.name,mode='live Stonefish + SVIn2 + RTAB-Map simultaneous, B0, no bag playback',
                 start_source_ns=lo,end_source_ns=hi,source_span_s=src_s,recorder_wall_span_s=wall_s,
                 terminal_event=terminal,clock=clock,received_topics=metrics,
                 stereo_exact=dict(raw_pairs=len(raw),raw_calibrated_pairs=len(raw_cal),
                                   observed_stage3_paired_camera_info=len(stage3_pairs),
                                   stage3_pairs_without_exact_raw=len(stage3_pairs-raw_cal)),
                 admitted_pose_count=len(admitted),unadmitted_stage3_pose_ticks=sorted(set(ticks[POSE])-admitted),
                 pilot_pause_intervals_source_ns=spans,mapping=mapping,tf=tf,
                 rate_note='Bag-observed task-window update rates. The content-changed grid count cannot be raised by replaying an unchanged grid.',
                 control_boundary='mapping only; no Nav2 or new feedback path')
    with output.open('x') as f:
        json.dump(summary,f,indent=2,allow_nan=False)
        f.write('\n')
    print(json.dumps(summary,indent=2))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    ap.add_argument('--output',type=Path)
    args=ap.parse_args()
    audit(args.run.resolve(),args.output or args.run/'live_metrics.json')


if __name__=='__main__':
    main()
