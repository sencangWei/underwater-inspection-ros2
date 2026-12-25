"""Score a B0 online candidate log against recorded Stonefish reference. No pose refit."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
from collections import Counter
from pathlib import Path
import json
import re
import sqlite3
import sys

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation

from evaluate_fls_normal import yaw
from fls_profile import FORBIDDEN, FLS_TOPIC
from local_mapping_odom import source_ns


def messages(db, topic, cls):
    for row, in db.execute('SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY id',(topic,)):
        msg = deserialize_message(row,cls)
        yield source_ns(msg.header.stamp),msg


def metrics(errors):
    return dict(n=len(errors),rmse_cm=float(np.mean(errors**2)**.5*100),
                p95_cm=float(np.percentile(errors,95)*100))


def live_score(run):
    events = {}
    losses = []
    for line in (run/'pilot.jsonl').read_text().splitlines():
        event = json.loads(line)
        if event['event']=='tracking_loss':
            losses.append(event['source_ns'])
        if event['event'] in ('task_started','task_finished','run_failed'):
            events[event['event']] = event['source_ns']
    start = events['task_started']
    end = events.get('task_finished',events.get('run_failed'))
    if not end or end<=start:
        raise ValueError('missing task boundary')
    losses = [t for t in losses if start<=t<end]
    with (run/'feedback.jsonl').open() as stream:
        stale = [v['source_clock_ns'] for v in map(json.loads,stream)
                 if v.get('stream')=='odometry' and v.get('reason')=='stale_source_stamp']
    near_stale = sum(any(abs(t-s)<=20_000_000 for s in stale) for t in losses)
    log = (run/'run.log').read_text(errors='replace')
    if re.search(r'\[(SVIN_SONAR_CONFIG|SVIN_SONAR_INPUT|STAGE2_SONAR_FACTOR)\]', log):
        raise ValueError('unexpected native sonar input')
    matched = []
    for line in log.splitlines():
        if '[STAGE2_VIO_STATE] phase=optimized' in line:
            fields = dict(re.findall(r'(\w+)=(\S+)',line))
            if start<=int(fields['frame_ns'])<end:
                matched.append([int(fields['matched_left']),int(fields['matched_right'])])
    with sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True) as db:
        topics = dict(db.execute('SELECT name,count(*) FROM topics JOIN messages ON topics.id=messages.topic_id GROUP BY name'))
        if not topics.get(FLS_TOPIC) or any(FORBIDDEN.search(t) for t in topics):
            raise ValueError('unexpected recorded sensor set')
        def poses(topic):
            return np.array([(s,m.pose.pose.position.x,-m.pose.pose.position.y,yaw(m))
                             for s,m in messages(db,topic,Odometry)])
        truth = poses('/bluerov2/odometry')
        odom = poses('/stage2/feedback/odometry')
        imu = np.array([(s,m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z)
                        for s,m in messages(db,'/bluerov2/imu',Imu)])
    if not np.all(np.diff(truth[:,0])>0) or np.max(np.diff(truth[:,0]))>50_000_000:
        raise ValueError('reference clock gap')
    truth[:,1:3] -= truth[0,1:3].copy()
    truth[:,3] = np.unwrap(truth[:,3])

    def compare(rows):
        if not len(rows) or rows[:,0].min()<truth[0,0] or rows[:,0].max()>truth[-1,0]:
            raise ValueError('invalid observation coverage')
        expected = np.stack([np.interp(rows[:,0],truth[:,0],v) for v in truth[:,1:].T],axis=1)
        return metrics(np.linalg.norm(expected[:,:2]-rows[:,1:3],axis=1)), expected[:,2]

    odom = odom[(odom[:,0]>=start)&(odom[:,0]<end)]
    baseline, ref_yaw = compare(odom)
    errors = np.rad2deg(np.angle(np.exp(1j*(odom[:,3]-ref_yaw))))
    online = [json.loads(line) for line in (run/'fls_cloud/normal_candidate.jsonl').read_text().splitlines()]
    online = [v for v in online if start<=v['stamp']<end]
    if len({v['epoch'] for v in online})!=1:
        raise ValueError('missing or mixed epochs')
    raw = np.array([[v['stamp'],*v['raw'][:2]] for v in online])
    adjusted = raw.copy()
    adjusted[:,1:] += np.array([v['shift'] for v in online])
    dt = np.diff(imu[:,0])*1e-9
    if np.any(dt<=0):
        raise ValueError('invalid IMU clock')
    rot = Rotation.identity()
    gyro = []
    for delta in Rotation.from_rotvec(.5*(imu[1:,1:]+imu[:-1,1:])*dt[:,None]):
        rot = rot*delta
        gyro.append(rot.as_euler('ZYX')[0])
    delta_yaw = np.interp(odom[:,0],imu[1:,0],np.unwrap(gyro))-ref_yaw
    if not np.all(np.diff(raw[:,0])>0) or not np.isfinite(adjusted).all():
        raise ValueError('invalid candidate pose sequence')
    first = next((i for i,v in enumerate(online) if v['status']=='updated'),None)
    after = None if first is None else dict(first_s=(online[first]['stamp']-start)*1e-9,
                                             input=compare(raw[first:])[0],
                                             candidate=compare(adjusted[first:])[0])
    return dict(task_s=round((end-start)*1e-9,3),finished='task_finished' in events,
                losses=len(losses),losses_near_stale_20ms=near_stale,after_first_update=after,
                truth_xy_span_cm=(100*np.ptp(truth[(truth[:,0]>=start)&(truth[:,0]<end),1:3],axis=0)).tolist(),
                feedback_xy_span_cm=(100*np.ptp(odom[:,1:3],axis=0)).tolist(),
                feedback=baseline, feedback_yaw_p95_deg=float(np.percentile(abs(errors),95)),
                gyro_yaw_p95_deg=float(np.percentile(abs(np.rad2deg(delta_yaw-delta_yaw[0])),95)),
                imu_max_gap_ms=float(dt.max()*1000),fls_recorded=topics[FLS_TOPIC],
                matched_left_right_median=np.median(matched,axis=0).tolist(),
                statuses=Counter(v['status'] for v in online),
                input_at_fls=compare(raw)[0],candidate_at_fls=compare(adjusted)[0])


if __name__ == '__main__':
    print(json.dumps(live_score(Path(sys.argv[1])),indent=2,allow_nan=False))
