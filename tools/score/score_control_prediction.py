"""Compare online state and its individual timestamped anchor at each control tick."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from score_live_fls import Odometry, messages, metrics, yaw


def score(run):
    rows = []
    end = None
    with (run/'pilot.jsonl').open() as stream:
        for row in map(json.loads, stream):
            if row['event']=='task_finished':
                end = row['source_ns']
                break
            if row['event']=='control_prediction':
                rows.append(row)
    if not end or not rows:
        raise ValueError('missing completed prediction trial')

    with sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True) as db:
        def load(topic):
            return {s:(m.pose.pose.position.x,m.pose.pose.position.y,yaw(m))
                    for s,m in messages(db,topic,Odometry)}
        truth = load('/bluerov2/odometry')
        feedback = load('/stage2/feedback/odometry')
    stamps = np.asarray(list(truth))
    ref = np.array(list(truth.values()))
    ref[:,:2] -= ref[0,:2].copy()
    ref[:,2] = np.unwrap(ref[:,2])
    ticks = np.asarray([r['source_ns'] for r in rows])
    age = np.asarray([r['source_ns']-r['anchor_ns'] for r in rows])/1e6
    if (not 0<age.min()<=age.max()<=350 or ticks.min()<stamps.min() or ticks.max()>stamps.max()
            or np.any(np.diff(ticks)<=0) or not np.all((np.diff(stamps)>0)&(np.diff(stamps)<=50_000_000))):
        raise ValueError('unexpected reference or prediction clock')
    target = np.stack([np.interp(ticks,stamps,x) for x in ref.T],axis=1)
    def errors(state):
        e = np.array(state)-target
        return dict(**metrics(np.linalg.norm(e[:,:2],axis=1)),
                    yaw_p95_deg=float(np.percentile(abs(np.rad2deg(np.angle(np.exp(1j*e[:,2])))),95)))
    bridge = [r for r in rows if r['bridge']]
    with (run/'feedback.jsonl').open() as stream:
        stale = [(r['source_ns'], r['source_clock_ns']) for r in map(json.loads,stream)
                 if r.get('stream')=='odometry' and r.get('reason')=='stale_source_stamp'
                 and ticks[0]<=r['source_clock_ns']<end]
    old = np.array([feedback[r['anchor_ns']] for r in rows])
    current = np.array([(*r['xy'],r['yaw']) for r in rows])
    anchors = np.array([r['anchor_ns'] for r in rows])
    if anchors.min()<stamps.min():
        raise ValueError('missing anchor reference')
    start_xy = np.stack([np.interp(anchors,stamps,x) for x in ref[:,:2].T],axis=1)
    movement = target[:,:2]-start_xy
    predicted_movement = current[:,:2]-old[:,:2]
    return dict(predictions=len(rows),bridged_ticks=len(bridge),
                stale_feedback_anchors=len({s for s,_ in stale}),
                held_motion=metrics(np.linalg.norm(movement,axis=1)),
                predicted_motion=metrics(np.linalg.norm(predicted_movement-movement,axis=1)),
                bridged_anchors=len({r['anchor_ns'] for r in bridge}),
                age_p95_ms=float(np.percentile(age,95)),age_max_ms=float(age.max()),
                held_anchor=errors(old),
                predicted=errors(current))


if __name__=='__main__':
    print(json.dumps(score(Path(sys.argv[1])),indent=2,allow_nan=False))
