"""Offline-only validation of live detour decisions, using unmodified bag poses."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
from bisect import bisect_right
from collections import Counter
from pathlib import Path
import csv
import json
import sqlite3
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from score_live_fls import messages, Odometry, metrics
from geometry_msgs.msg import WrenchStamped


def right_intervals(pilot,start,end):
    """Decision dwell from state changes. Split on loss or missing heartbeat."""
    intervals=[]
    first=last=None
    for row in pilot:
        t=row.get('source_ns',0)
        if not start<=t<=end or row['event'] not in ('detour','tracking_loss','task_finished'):
            continue
        right=row['event']=='detour' and row['decision']=='right'
        if first is not None and (not right or t-last>350_000_000):
            intervals.append((first,t if t-last<=350_000_000 else last))
            first=None
        if right:
            if first is None:
                first=t
            last=t
    if first is not None:
        intervals.append((first,last))
    return intervals


def pause_context(losses, snapshots):
    """Last rejected odometry sample in the preceding 50 ms, not causal attribution."""
    rejected = sorted(((e['output_ns'], e['reason']) for e in snapshots
                       if e.get('event') == 'snapshot' and e.get('stream') == 'odometry'
                       and e.get('output_ns') is not None and e.get('reason')
                       and e['reason'] != 'selected_source_admitted'), key=lambda pair: pair[0])
    counts = Counter()
    for stamp in losses:
        i = bisect_right(rejected, stamp, key=lambda pair: pair[0]) - 1
        matched = i >= 0 and stamp - rejected[i][0] <= 50_000_000
        counts[rejected[i][1] if matched else 'unmatched'] += 1
    return counts


def score(run,trace=None):
    pilot=list(map(json.loads,(run/'pilot.jsonl').read_text().splitlines()))
    start,end=[e['source_ns'] for e in pilot if e['event'] in ('task_started','task_finished')]
    steps=[e for e in pilot if e['event']=='detour' and start<=e['source_ns']<end]
    moves=[e for e in steps if e['decision']=='right']
    offsets=[e for e in steps if e['decision']=='offset_forward']
    if any(not e['engaged'] or not 0<=e['source_ns']-e['map_ns']<=500_000_000 for e in moves+offsets):
        raise ValueError('unverified detour movement')
    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    def poses(topic):
        return np.array([(s,m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z)
                         for s,m in messages(db,topic,Odometry)])
    try:
        contacts=db.execute("SELECT count(*) FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name LIKE '/inspection/contact/%'").fetchone()[0]
        commands={t:[msg.wrench.force.x,msg.wrench.force.y] for t,msg in
                  messages(db,'/bluerov2/thruster_manager/input_stamped',WrenchStamped)}
        truth=poses('/bluerov2/odometry')
        obs=poses('/stage2/feedback/odometry')
    finally:
        db.close()
    if np.any(np.diff(truth[:,0])<=0) or truth[0,0]>start or truth[-1,0]<end:
        raise ValueError('incomplete or regressed reference')
    def xy(t):
        return np.stack([np.interp(t,truth[:,0],v) for v in truth[:,1:3].T],axis=-1)
    obs=obs[(obs[:,0]>=start)&(obs[:,0]<end)]
    error=obs[:,1:3]-(xy(obs[:,0])-truth[0,1:3])
    section=truth[(truth[:,0]>=start)&(truth[:,0]<end)]
    gap=np.hypot(section[:,1]+1.3,section[:,2])-.75
    logs=(run/'run.log').read_text(errors='replace')
    def matched(row):
        t=row['source_ns']
        return t in commands and commands[t]==row['force']
    if trace:
        with trace.open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['source_ns','elapsed_s','decision','engaged','map_age_ms','matched_wrench',
                             'force_x_N','force_y_N','estimated_forward_m','estimated_right_m',
                             'truth_north_delta_m','truth_east_delta_m'])
            for r in steps:
                t=r['source_ns']
                writer.writerow([t,(t-start)/1e9,r['decision'],r['engaged'],
                                 (t-r['map_ns'])/1e6 if r['map_ns'] else '',matched(r),
                                 *r['force'],*r['local'],*(xy(t)-xy(start))])
    losses = [e['source_ns'] for e in pilot if e['event']=='tracking_loss' and start <= e['source_ns'] < end]
    rejected = None
    if (run/'feedback.jsonl').is_file():
        with (run/'feedback.jsonl').open() as stream:
            rejected = pause_context(losses, map(json.loads, stream))
    result=dict(contact_messages=contacts,matched_right_reports=sum(map(matched,moves)),
                matched_reports=sum(map(matched,steps)),reports=len(steps),completed=json.loads((run/'summary.json').read_text())['completed'],
                task_s=(end-start)*1e-9,position=metrics(np.linalg.norm(error,axis=1)),
                truth_displacement_m=(xy(end)-xy(start)).tolist(),
                center_to_main_pier_surface_min_m=float(gap.min()),
                pause_count=len(losses),last_rejection_within_50ms=rejected,
                decisions=Counter(e['decision'] for e in steps),
                handoff=Counter(e['decision'] for e in steps if e['engaged']),
                acoustic_factors=logs.count('[B0_ORBIT_FACTOR]'),
                right_reports=len(moves),offset_reports=len(offsets),
                matched_offset_reports=sum(map(matched,offsets)),
                last_decision=steps[-1]['decision'] if steps else None,
                task_scope='local_step',full_detour_verified=False)
    intervals=right_intervals(pilot,start,end)
    durations=[(b-a)*1e-9 for a,b in intervals]
    if intervals:
        def segment(a,b):
            window=obs[(obs[:,0]>=a)&(obs[:,0]<b)]
            errors=window[:,1:3]-(xy(window[:,0])-truth[0,1:3])
            return dict(seconds=(b-a)*1e-9,truth_ne_m=(xy(b)-xy(a)).tolist(),
                        horizontal=metrics(np.linalg.norm(errors,axis=1)) if len(window) else None)
        result['first_command_before']=segment(start,intervals[0][0])
        result['right_commands']=[segment(a,b) for a,b in intervals]
        result['after_last_command']=segment(intervals[-1][1],end)
    result.update(right_intervals=len(durations),longest_right_s=max(durations,default=0.),
                  total_right_s=sum(durations))
    if moves:
        t=moves[0]['source_ns']
        after=section[section[:,0]>=t]
        result.update(first_right_s=(t-start)*1e-9,
                      right_map_age_max_ms=max((e['source_ns']-e['map_ns'])/1e6 for e in moves),
                      right_force_peak_N=max(e['force'][1] for e in moves),
                      truth_after_handoff_m=(xy(end)-xy(t)).tolist(),
                      max_right_m=float(after[:,2].max()-xy(t)[1]))
    return result


if __name__=='__main__':
    print(json.dumps(score(Path(sys.argv[1]),Path(sys.argv[2]) if len(sys.argv)>2 else None),indent=2,allow_nan=False))
