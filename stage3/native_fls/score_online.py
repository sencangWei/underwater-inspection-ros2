"""Audit a completed live pier run. No replay or post-fit correction."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import json
import sqlite3
import sys
from pathlib import Path

from orbit_score import task_clock, read, truth_direction
from orbit_audit import fields, verify_observations, layer_agreement
from audit import axis_errors
from run_b0_native_timing_replay import state_row
from score_live_fls import messages, Odometry, metrics
from fls_native_measurement import measure
from fls_profile import FLS_TOPIC, FORBIDDEN
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.serialization import deserialize_message
import numpy as np


def evaluate(run,out):
    summary=json.loads((run/'summary.json').read_text())
    build=json.loads((run/'config_snapshot/native-build.json').read_text())
    if not (summary['completed'] and summary['capture_complete'] and summary['feedback_source']=='svin2'
            and summary['sensor_profile']['native_sonar_factors'] and build['mode']=='B0 live orbit'):
        raise ValueError('requires a completed online orbit capture')
    events=read(run/'pilot.jsonl')
    start,=[e['source_ns'] for e in events if e['event']=='task_started']
    finish,=[e for e in events if e['event']=='task_finished']
    end=finish['source_ns']
    lines=(run/'run.log').read_text(errors='replace').splitlines()
    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        if any(FORBIDDEN.search(t) for t, in db.execute('SELECT name FROM topics')):
            raise ValueError('unexpected sensor')
        raw={s:measure(np.frombuffer(m.data,np.uint8).reshape(m.height,m.width))
             for s,m in messages(db,FLS_TOPIC,Image)}
        states=[state_row(m) for _,m in messages(db,'/stage2_vio/okvis_odometry',Odometry)]
        quality=[json.loads(deserialize_message(blob,String).data) for blob, in db.execute(
            "SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/stage2_vio/stage2_state_quality') ORDER BY id")]
        feedback=[s for s,_ in messages(db,'/stage2/feedback/odometry',Odometry)]
        commands=[s for s,m in messages(db,'/bluerov2/thruster_manager/input_stamped',WrenchStamped)
                  if abs(m.wrench.force.x)+abs(m.wrench.force.y)+abs(m.wrench.torque.z)>1e-6]
    finally:
        db.close()
    stamps=np.asarray([r['source_ns'] for r in states if start<=r['source_ns']<end])
    if not len(stamps) or np.any(np.diff(stamps)<=0):
        raise ValueError('invalid native timestamps')
    active,_=task_clock(stamps,start,events,finish)
    verified=verify_observations(lines,build['settings'],raw,stamps,active,start,end)
    factors={int(fields(l)['frame_ns']) for l in lines if '[B0_ORBIT_FACTOR]' in l}
    factors={s for s in factors if start<=s<end}
    received={e['stamp_ns'] for e in events if e['event']=='odom_receipt' and start<=e['source_ns']<end}
    linked=factors.intersection(stamps,feedback,received)
    if not linked:
        raise ValueError('no factor timestamps reached pilot')
    first_receipt=min(e['source_ns'] for e in events if e['event']=='odom_receipt' and e['stamp_ns'] in linked)
    after=sum(first_receipt<s<end for s in commands)
    if not after:
        raise ValueError('no horizontal actuation after FLS update')
    bracketed=set()
    for packet in (run/'fls_cloud').glob('[0-9]*.npz'):
        if first_receipt<=int(packet.stem)<end:
            with np.load(packet) as scan:
                bracketed.update(int(ns) for ns in scan['bracket'])
    if not linked.intersection(bracketed):
        raise ValueError('no common native, feedback, pilot and FLS map pose stamps')
    out.mkdir(exist_ok=True,parents=True)
    np.savetxt(out/'factor-path.csv',[(s,int(s in stamps),int(s in feedback),int(s in received),int(s in bracketed))
                                    for s in sorted(factors) if start<=s<end],
               fmt='%d',delimiter=',',comments='',header='factor_frame_ns,native,feedback,pilot,map_bracket')
    for name,records in [('state',states),('quality',quality)]:
        (out/f'native-{name}.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    axes=axis_errors(run,out,feedback[0],start,end)
    layers=layer_agreement(out,raw,events,start,finish,task_clock)
    xy=np.genfromtxt(out/'task-errors.csv',delimiter=',',names=True)['horizontal_cm']/100
    _,yaw=truth_direction(run,stamps)
    result=dict(run=run.name,online=axes,after_first_factor=metrics(xy[stamps>=min(factors)]),
                factor_audit=verified,layers=layers,raw_fls_images=len(raw),pilot_factor_stamps=len(linked),
                pilot_and_map_factor_stamps=len(linked.intersection(bracketed)),
                pilot_odom_stamps=len(received),horizontal_commands_after_first_receipt_stamp=after,
                stereo_sync_drops=sum('[FRAME_SYNC_DROP]' in l for l in lines),
                losses=finish['loss_count'],recoveries=finish['recovery_count'],paused_s=finish['paused_ns']/1e9,
                yaw_span_deg=float(np.ptp(yaw)),duration_s=(end-start)/1e9,
                map_status=json.loads((run/'fls_cloud/status.json').read_text()))
    (out/'online.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(axes, 'pilot matches',len(linked),'of',len(factors),'layer gap cm',layers['center_gap_cm'])


if __name__=='__main__':
    evaluate(*map(Path,sys.argv[1:]))
