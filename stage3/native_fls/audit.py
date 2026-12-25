"""Independent audit of native factor timestamps and ranges against the sealed bag."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import ctypes
import re
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from fls_native_measurement import measure
from live_opti_acoustic_cloud import RAW_FLS


def raw_distances(bag):
    zstd=ctypes.CDLL('libzstd.so.1')
    decode=zstd.ZSTD_decompress
    decode.argtypes=[ctypes.c_void_p,ctypes.c_size_t,ctypes.c_void_p,ctypes.c_size_t]
    decode.restype=ctypes.c_size_t
    buf=ctypes.create_string_buffer(65536)
    data={}
    db=sqlite3.connect((bag/f'{bag.name}_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        for payload, in db.execute('SELECT data FROM messages JOIN topics ON topics.id=topic_id WHERE topics.name=? ORDER BY messages.id',(RAW_FLS,)):
            size=decode(buf,len(buf),payload,len(payload))
            if not 0<size<=len(buf):
                raise ValueError('bad compressed ping')
            m=deserialize_message(buf[:size],Image)
            ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            assert ns not in data
            data[ns]=measure(np.frombuffer(m.data,np.uint8).reshape(m.height,m.width))
    finally:
        db.close()
    return data


def audit(log,bag,start,end,plane=False):
    reference=None
    raw=raw_distances(bag)
    used=set()
    task=[]
    deltas=[]
    delays=[]
    for line in log.read_text(errors='replace').splitlines():
        if '[B0_FLS_FACTOR]' not in line:
            continue
        row=dict(re.findall(r'(\w+)=(\S+)',line))
        a,b,t=[int(row[k]) for k in ('anchor_ns','end_ns','frame_ns')]
        p,q,r,s=[int(row['p'+str(i)]) for i in range(4)]
        if plane:
            if reference is None:
                reference=(a,p,q)
                used.update([p,q])
            assert reference==(a,p,q) and a<start and a<b
        else:
            assert 4_000_000_000<=b-a<=8_000_000_000
            assert not used.intersection([p,q])
        assert p<=a<q<r<=b<s<=t and max(q-p,s-r)<=115000000
        assert not used.intersection([r,s])
        used.update([p,q,r,s])
        delta=np.interp(a,[p,q],[raw[p],raw[q]])-np.interp(b,[r,s],[raw[r],raw[s]])
        # glog writes six significant digits. Allow half the last printed unit.
        assert np.isclose(delta,float(row['delta_m']),rtol=5.01e-6,atol=1e-10)
        if start<=t<end:
            task.append(t)
        delays.append((t-b)*1e-6)
        deltas.append(abs(delta))
    assert deltas
    return dict(pings=len(raw),unique_pings_used=len(used),factors=len(deltas),
                task_factors=len(task),max_task_gap_s=float(np.max(np.diff([start,*task,end]))*1e-9),
                shared_reference=plane,over_1mm=sum(int(x>.001) for x in deltas),
                delay_ms_p50_p95=np.percentile(delays,[50,95]).tolist())


def axis_errors(run,arm,anchor,start,end):
    """Evaluate in the B0 initial heading coordinates used by paired_score."""
    import json
    from scipy.spatial.transform import Rotation
    from score_live_fls import messages, Odometry, metrics

    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        truth=[]
        for ns,msg in messages(db,'/bluerov2/odometry',Odometry):
            p=msg.pose.pose.position
            truth.append((ns,p.x,p.y))
    finally:
        db.close()
    data={d['source_ns']:d for d in map(json.loads,(arm/'native-state.jsonl').read_text().splitlines())}
    stamps=np.array(sorted(t for t in data if start<=t<end))
    h=Rotation.from_quat(data[anchor]['quaternion']).apply([1,0,0])
    base=Rotation.from_euler('z',np.arctan2(h[1],h[0]))*Rotation.from_matrix(np.diag([1.,-1.,-1.]))
    pos=np.array([data[t]['position'] for t in stamps])
    xy=base.apply(pos-data[anchor]['position'])[:,:2]
    ts,x,y=np.array(truth).T
    ref=np.column_stack([np.interp(stamps,ts,a-a[0]) for a in (x,y)])
    diff=xy-ref
    e=abs(diff)
    horizontal=np.linalg.norm(e,axis=1)
    paused=np.zeros(len(stamps),dtype=bool)
    for event in map(json.loads,(run/'pilot.jsonl').read_text().splitlines()):
        if event['event']=='tracking_resumed':
            t=event['source_ns']
            paused|=(stamps>=t-event['pause_ns'])&(stamps<t)
    np.savetxt(arm/'task-errors.csv',np.column_stack((stamps,(stamps-start)*1e-9,
               xy,ref,diff*100,horizontal*100,paused)),delimiter=',',
               fmt=['%d','%.6f',*(['%.9f']*7),'%d'],comments='',
               header='source_ns,elapsed_s,x_m,y_m,truth_x_m,truth_y_m,dx_cm,dy_cm,horizontal_cm,capture_paused')
    quality={d['source_ns']:d['horizontal_valid']
             for d in map(json.loads,(arm/'native-quality.jsonl').read_text().splitlines())}
    return dict(forward=metrics(e[:,0]),lateral=metrics(e[:,1]),horizontal=metrics(horizontal),
                during_capture_pauses=metrics(horizontal[paused]) if paused.any() else None,
                valid_horizontal=sum(bool(quality.get(t)) for t in stamps),
                last_10s=metrics(horizontal[stamps>=end-10_000_000_000]))


def delta_errors(run,log,start,end):
    """Post-run check only. Compare B0 measured range differences to true forward travel."""
    from score_live_fls import messages, Odometry
    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        ts,x=np.array([(t,m.pose.pose.position.x)
                       for t,m in messages(db,'/bluerov2/odometry',Odometry)]).T
    finally:
        db.close()
    rows=[]
    for line in log.read_text(errors='replace').splitlines():
        if '[B0_FLS_FACTOR]' not in line:
            continue
        row=dict(re.findall(r'(\w+)=(\S+)',line))
        a,b=int(row['anchor_ns']),int(row['end_ns'])
        if start<=b<end and a<b:
            rows.append((b-a,float(row['delta_m']),np.interp(b,ts,x)-np.interp(a,ts,x)))
    if not rows:
        return dict(n=0)
    dt,sonar,truth=np.array(rows).T
    error=(sonar-truth)*1000
    return dict(n=len(dt),median_interval_s=float(np.median(dt)*1e-9),
                measured_travel_mm_p50=float(np.median(abs(sonar))*1000),
                true_travel_mm_p50=float(np.median(abs(truth))*1000),
                forward_delta_error_mm_p95=float(np.percentile(abs(error),95)),
                mean_signed_error_mm=float(error.mean()))
