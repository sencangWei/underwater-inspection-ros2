"""Sequential replay of saved receiver endpoints. Read world pose only after estimation."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3
from time import perf_counter

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from fls_normal_track import NormalTrack
from local_mapping_odom import source_ns


def replay(run):
    track = NormalTrack()
    counts = Counter()
    rows, cost = [], []
    with (run/'fls_cloud/sweep_shadow.jsonl').open() as stream:
        for line in stream:
            sample = json.loads(line)
            stamp = sample['stamp']
            # The archive stores position = raw pose + previous observer delta.
            raw = np.array(sample['position'])[:2] - sample['shift']
            with np.load(run/'fls_cloud'/f'{stamp}.npz', allow_pickle=False) as packet:
                epoch, xyz = str(packet['epoch']), packet['xyz']
            start = perf_counter()
            reason = track.observe(stamp, epoch, xyz)
            cost.append(1000*(perf_counter()-start))
            if sample['elapsed'] >= 0:
                counts[reason] += 1
                rows.append([stamp, sample['elapsed'], *raw, *track.shift, reason=='updated'])
    return np.asarray(rows), counts, np.percentile(cost, 95)


def yaw(msg):
    q = msg.pose.pose.orientation
    return np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def score(run, rows):
    truth, feedback = [], []
    with (run/'pilot.jsonl').open() as stream:
        start = next(json.loads(line)['source_ns'] for line in stream if '"task_started"' in line)
    db = (run/'raw/raw_0.db3').resolve().as_uri()
    with sqlite3.connect(db+'?mode=ro',uri=True) as conn:
        for data, in conn.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/bluerov2/odometry') ORDER BY id"):
            msg = deserialize_message(data, Odometry)
            p = msg.pose.pose.position
            truth.append([source_ns(msg.header.stamp), p.x, -p.y, yaw(msg)])
        for data, in conn.execute("SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/stage2/feedback/odometry') ORDER BY id"):
            msg = deserialize_message(data, Odometry)
            feedback.append([source_ns(msg.header.stamp), yaw(msg)])
    truth = np.asarray(truth)
    if not np.all(np.diff(truth[:,0]) > 0):
        raise ValueError('invalid reference clock')
    i = np.searchsorted(truth[:,0],rows[:,0])
    if (i.min()==0 or i.max()>=len(truth) or np.max(truth[i,0]-truth[i-1,0])>50_000_000):
        raise ValueError('missing truth bracket')
    # B0 starts with identity heading. Only subtract the initial vehicle origin.
    gt = np.stack([np.interp(rows[:,0],truth[:,0],v-v[0]) for v in truth[:,1:3].T],axis=1)
    stamps, heading = np.asarray(feedback).T
    valid = (stamps>=truth[0,0]) & (stamps<=truth[-1,0])
    elapsed = (stamps-start)*1e-9
    err = heading-np.interp(stamps,truth[:,0],np.unwrap(truth[:,3]))
    yaw_deg = abs(np.rad2deg(np.angle(np.exp(1j*err))))
    windows = [('task',0,np.inf)]
    if (run/'config_snapshot/area-sweep').exists():
        windows.extend([('main',34,172),('side',410,548)])
    result = {}
    for name,lo,hi in windows:
        mask = (rows[:,1]>=lo)&(rows[:,1]<hi)
        if not mask.any():
            continue
        result[name] = metrics = dict(samples=int(mask.sum()), updates=int(rows[mask,-1].sum()))
        select = valid & (elapsed>=lo) & (elapsed<hi)
        if select.any():
            metrics['feedback_yaw_p95_deg'] = round(float(np.percentile(yaw_deg[select],95)),3)
        for key,v in [('input',rows[:,2:4]),('candidate',rows[:,2:4]+rows[:,4:6])]:
            e = np.linalg.norm((v-gt)[mask],axis=1)*100
            metrics[key] = dict(rmse_cm=round(float(np.mean(e**2)**.5),3),
                                p95_cm=round(float(np.percentile(e,95)),3))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',nargs='+',type=Path)
    for run in parser.parse_args().runs:
        rows, counts, cost = replay(run)
        print(json.dumps(dict(run=str(run.resolve()), counts=counts, update_p95_ms=round(cost,3),
                              scores=score(run,rows)),allow_nan=False), flush=True)
