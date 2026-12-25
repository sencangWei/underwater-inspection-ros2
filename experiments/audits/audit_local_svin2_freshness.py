"""Score bounded same-source SVIn2 replay traces, with offline truth only."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from run_local_svin2_freshness import CAMERAS, CLOCK, quantiles

MS = 1_000_000
GATE = 250*MS


def index(rows):
    return {r['source_ns']:r for r in rows}


def ms(values):
    return quantiles([v/MS for v in values])


def score(trace):
    first, lower, upper = (trace[k] for k in ('first_source_ns','score_start_ns','last_source_ns'))
    wall0 = trace['wall_start_ns']
    events, inputs = trace['events'], trace['inputs']
    if any(r.get('truth_comparison') or r['feedback_source']!='svin2' for r in events['status']):
        raise ValueError('non-SVIn2 feedback observed')
    clock_wall = [r['wall_ns'] for r in inputs[CLOCK]]
    clock_src = [r['source_ns'] for r in inputs[CLOCK]]
    def clock_at(recv):
        i = bisect_right(clock_wall,recv)-1
        return clock_src[i] if i>=0 else first
    left,right = [index(inputs[t]) for t in CAMERAS]
    pairs = set(left)&set(right)
    eligible = {t for t in pairs if lower<=t<=upper}
    native = {t:r for t,r in index(events['native']).items() if t in eligible}
    admitted = {t:r for t,r in index(events['admitted']).items() if t in eligible}
    status = [r for r in events['status'] if r['source_clock_ns']<=upper
              and r['publish_monotonic_ns']<=wall0+upper-first]
    updates = {r['source_ns']:r for r in status if r['odometry_published'] and r['source_ns'] in eligible}
    admitted = {t:r for t,r in admitted.items() if t in updates}
    update_ages = [r['source_clock_ns']-r['source_ns'] for r in updates.values()]
    if any(a>GATE or a<0 for a in update_ages):
        raise ValueError('an out-of-window pose was admitted on the scored interval')
    previous, replaced = None,[]
    for r in updates.values():
        if previous is not None:
            replaced.append(r['source_clock_ns']-previous)
        previous = r['source_ns']
    # Apply the newest actual status sampled by source clock, not the irregular
    # dispatch event rate. Exclude the held clock after end-of-replay.
    ordered = sorted(status,key=lambda r:r['source_clock_ns'])
    stamps = [r['source_clock_ns'] for r in ordered]
    grid = range(lower,upper,10*MS)
    indices = (bisect_right(stamps,t)-1 for t in grid)
    snapshots = [(t,ordered[i] if i>=0 else None) for t,i in zip(grid,indices)]
    native_src = [clock_at(r['recv_wall_ns'])-t for t,r in native.items()
                  if r['recv_wall_ns']<=wall0+upper-first]
    native_wall = [r['recv_wall_ns']-max(left[t]['wall_ns'],right[t]['wall_ns']) for t,r in native.items()
                   if r['recv_wall_ns']<=wall0+upper-first]
    native_expected = [r['recv_wall_ns']-(wall0+t-first) for t,r in native.items()
                       if r['recv_wall_ns']<=wall0+upper-first]
    reasons = Counter()
    valid = 0
    held_ages = []
    for tick, r in snapshots:
        if r is None:
            reasons['no_feedback_status']+=1
            continue
        age = tick-r['source_ns'] if r['source_ns'] is not None else None
        if age is not None and age>=0:
            held_ages.append(age)
        if age is not None and age>GATE:
            reasons['source_pose_over_age']+=1
        elif r['horizontal_valid']:
            valid+=1
        else:
            reasons[r['reason']]+=1
    packet = {name:ms([r['wall_ns']-(wall0+r['schedule_src_ns']-first) for r in rows])
              for name,rows in inputs.items()}
    fingerprint = {name:hashlib.sha256(json.dumps([(r['source_ns'],r['schedule_src_ns']) for r in rows]).encode()).hexdigest()
                   for name,rows in inputs.items()}
    return admitted,dict(window_relative_source_s=[(lower-first)/1e9,(upper-first)/1e9],
        replay_counts=trace['input_counts'], input_schedule_sha256=fingerprint, packet_dispatch_lateness_ms=packet,
        stereo_pairs_full=len(pairs), stereo_pairs_scored=len(eligible), native_poses_scored=len(native),
        native_pose_age_ms=ms(native_src), native_pose_over_250=sum(a>GATE for a in native_src),
        native_arrival_from_pair_dispatch_wall_ms=ms(native_wall),
        native_arrival_from_expected_sample_wall_ms=ms(native_expected),
        admitted_pose_age_ms=ms(update_ages), admitted_pose_over_250=sum(a>GATE for a in update_ages),
        previous_admitted_pose_age_at_replacement_ms=ms(replaced),
        previous_admitted_pose_age_at_replacement_over_250=sum(a>GATE for a in replaced),
        observed_exact_admitted=len(admitted), unique_router_updates_before_end=len(updates),
        controller_grid_samples_100hz=len(snapshots), controller_valid_grid_samples_100hz=valid,
        controller_valid_grid_fraction=valid/len(snapshots) if snapshots else None, controller_invalid_reasons=reasons,
        controller_latest_selected_pose_age_grid_ms=ms(held_ages),
        controller_age_over_250_grid_samples=reasons['source_pose_over_age'])


def pair_errors(all_admitted,truth_rows):
    truth = index(truth_rows)
    times = sorted(truth)
    if any(r['frame']!='world_ned' or r['child'] not in ('bluerov2/odometry','bluerov2/base_link')
           for r in truth.values()):
        raise ValueError('expected simulator truth in fixed NED/FRD')
    def truth_at(stamp):
        i = bisect_left(times,stamp)
        if i < len(times) and times[i]==stamp:
            return np.asarray(truth[stamp]['position']), Rotation.from_quat(truth[stamp]['quaternion'])
        if i==0 or i==len(times) or times[i]-times[i-1]>40*MS:
            return None
        lo,hi = times[i-1:i+1]
        a,b = truth[lo],truth[hi]
        f = (stamp-lo)/(hi-lo)
        p = (1-f)*np.asarray(a['position'])+f*np.asarray(b['position'])
        r = Slerp([0,1],Rotation.from_quat([a['quaternion'],b['quaternion']]))([f])[0]
        return p,r
    stamps = sorted(set.intersection(*(set(a) for a in all_admitted)))
    common = [(t,pq) for t in stamps if (pq:=truth_at(t)) is not None]
    if len(common)<2:
        return dict(exact_common_with_truth_count=len(common), by_arm=None)
    def yaw(rot):
        x,y,_ = rot.apply([1.,0.,0.])
        return math.atan2(y,x)
    t0,(p0,r0) = common[0]
    distances = [float(np.linalg.norm(p[:2]-p0[:2])) for _,(p,_) in common]
    stats = []
    for rows in all_admitted:
        a = rows[t0]
        base = np.asarray(a['position'])
        rotation = Rotation.from_rotvec([0.,0.,yaw(r0)-yaw(Rotation.from_quat(a['quaternion']))])
        xy = [float(np.linalg.norm((rotation.apply(np.asarray(rows[t]['position'])-base)-(p-p0))[:2]))
              for t,(p,_) in common]
        stats.append(dict(horizontal_rmse_m=math.sqrt(sum(e*e for e in xy)/len(xy)),
                          horizontal_error_m=quantiles(xy)))
    return dict(exact_common_with_truth_count=len(common), anchor_source_ns=t0,
                evaluated_duration_s=(common[-1][0]-t0)/1e9, offline_truth_max_horizontal_excursion_m=max(distances),
                alignment='first common sample: yaw and translation only, no fitted trajectory or scaling',
                by_arm=stats)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials',nargs='+',type=Path)
    args = parser.parse_args()
    traces = [json.loads((p/'trace.json').read_text()) for p in args.trials]
    paired = [score(t) for t in traces]
    if any(s[1]['input_schedule_sha256'] != paired[0][1]['input_schedule_sha256'] for s in paired[1:]):
        raise ValueError('trials did not replay the same raw input schedule')
    print(json.dumps(dict(trials={str(p):s[1] for p,s in zip(args.trials,paired)},
                          accuracy=pair_errors([s[0] for s in paired],traces[0]['truth'])),indent=2,ensure_ascii=False))
