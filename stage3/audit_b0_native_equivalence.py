"""Compare two options of one isolated estimator at exact input stamps."""

import argparse
import json
from pathlib import Path
import re

import numpy as np
from scipy.spatial.transform import Rotation

from audit_b0_marginal_latency import COUNTS, audit as marginal_audit, parse_marginal
from audit_b0_native_latency import metrics as native_metrics, samples as native_samples


CACHE = re.compile(r'\[B0_MARGINAL_AFFECTED_CACHE\] frame_ns=(\d+) used=([01]) retiring=(\d+) affected=(\d+) skipped=(\d+)')
FAST = re.compile(r'\[B0_MARGINAL_FAST_REMOVAL\] enabled=([01])')
REMOVE_KEYS = ('residual_calls','ceres_residual_ns','bookkeep_residual_ns','parameter_calls','ceres_parameter_ns','bookkeep_parameter_ns')
REMOVE = re.compile(r'\[B0_MARGINAL_REMOVE\] frame_ns=(\d+) '+r' '.join(k+r'=(\d+)' for k in REMOVE_KEYS))


def indexed(path, lo, hi):
    out = {}
    for line in path.read_text().splitlines():
        row = json.loads(line)
        stamp = row['source_ns']
        if not lo<=stamp<=hi:
            continue
        if stamp in out:
            raise ValueError(f'duplicate native output at {stamp}')
        out[stamp] = row
    return out


def values(errors):
    return dict(n=len(errors),p95=float(np.percentile(errors,95)),maximum=float(max(errors))) if len(errors) else dict(n=0)


def compare_states(a,b,qa,qb):
    ticks = sorted(a.keys()&b.keys())
    if not ticks:
        raise ValueError('no matching original pose stamps')
    if any((a[t]['frame'],a[t]['child'])!=(b[t]['frame'],b[t]['child']) for t in ticks):
        raise ValueError('different native pose frames')
    status_ticks = sorted(qa.keys()&qb.keys())
    flag_keys = ('horizontal_valid','horizontal_axes_only','covariance_source')
    changed_flags = [t for t in status_ticks if any(qa[t].get(k)!=qb[t].get(k) for k in flag_keys)]
    valid = [t for t in status_ticks if qa[t].get('horizontal_valid') is True
             and qb[t].get('horizontal_valid') is True and t not in changed_flags]
    output = dict(a_pose=len(a),b_pose=len(b),common_pose=len(ticks),a_quality=len(qa),b_quality=len(qb),
                  common_quality=len(status_ticks),changed_quality_ticks=changed_flags,
                  same_pose_ticks=a.keys()==b.keys(),same_quality_ticks=qa.keys()==qb.keys(),
                  exact_pose_rows=sum(a[t]==b[t] for t in ticks))
    for key in ('position','linear','angular'):
        d = np.array([a[t][key] for t in ticks])-np.array([b[t][key] for t in ticks])
        output[key+'_difference'] = values(np.linalg.norm(d,axis=1))
    ra,rb = (Rotation.from_quat([rows[t]['quaternion'] for t in ticks]) for rows in (a,b))
    output['orientation_difference_deg'] = values(np.rad2deg((ra.inv()*rb).magnitude()))
    for field in ('pose_covariance','twist_covariance'):
        changes = []
        if valid:
            lhs,rhs = (np.array([rows[t][field] for t in valid],dtype=float) for rows in (qa,qb))
            if lhs.shape!=(len(valid),36) or rhs.shape!=lhs.shape or not np.isfinite([lhs,rhs]).all():
                raise ValueError(f'full-state covariance must be complete at {field}')
            changes = np.linalg.norm(lhs-rhs,axis=1)/np.maximum(np.linalg.norm(lhs,axis=1),1e-15)
        output[field+'_relative_frobenius_difference'] = values(changes)
    return output


def scan_markers(lines, lo, hi):
    result = {}
    for line in lines:
        match = CACHE.search(line)
        if match:
            t,used,retiring,affected,skipped = map(int,match.groups())
            if lo<=t<=hi:
                if t in result or (not used and skipped):
                    raise ValueError('invalid adjacency instrumentation for one source stamp')
                result[t] = (used,retiring,affected,skipped)
    return result


def comparison_delta(left,right,keys,scale):
    ticks = sorted(left.keys()&right.keys())
    return {key:dict(n=len(d), median_b_minus_a=float(np.median(d)),
                     p95_b_minus_a=float(np.percentile(d,95)), faster_b=int(np.count_nonzero(d<0)))
            for key in keys
            for d in [np.array([right[t][key]-left[t][key] for t in ticks if key in left[t] and key in right[t]])/scale]
            if len(d)}


def removal_trace(lines, lo, hi):
    calls, flags = {}, set()
    for line in lines:
        if (mark:=FAST.search(line)):
            flags.add(int(mark[1]))
        if (mark:=REMOVE.search(line)):
            stamp,*parts = map(int,mark.groups())
            if lo<=stamp<=hi:
                row = calls.setdefault(stamp,dict.fromkeys(REMOVE_KEYS,0))
                for k,v in zip(REMOVE_KEYS,parts):
                    row[k] += v
    return calls,flags


def removal_summary(calls):
    return dict(frames=len(calls),residual_calls=sum(r['residual_calls'] for r in calls.values()),
                parameter_calls=sum(r['parameter_calls'] for r in calls.values()),
                **{k.removesuffix('_ns')+'_ms':values(np.array([r[k] for r in calls.values()])/1e6)
                   for k in REMOVE_KEYS if k.endswith('_ns')})


def audit(a,b,switch=None):
    cmds = [json.loads((p/'command.json').read_text()) for p in (a,b)]
    for key in ('source','player','candidate_sha256','config_sha256','domain','terminated_diagnostic'):
        if cmds[0][key]!=cmds[1][key]:
            raise ValueError(f'replay invariant changed: {key}')
    env = cmds[0]['env'].copy()
    if switch:
        if switch in env:
            raise ValueError('switch already set on baseline')
        env[switch] = '1'
    if env!=cmds[1]['env'] or any(c['truth_or_actuation_replayed'] or not c['record_state'] for c in cmds):
        raise ValueError('replay environments differ beyond the requested experiment')
    source = Path(cmds[0]['source'])
    events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
    lo = next(e['source_ns'] for e in events if e['event']=='task_started')
    terminal = 'run_failed' if cmds[0]['terminated_diagnostic'] else 'task_finished'
    hi = next(e['source_ns'] for e in events if e['event']==terminal)
    p,q = (tuple(indexed(r/(f+'.jsonl'),lo,hi) for r in (a,b)) for f in ('native-state','native-quality'))
    marginal_lists,overalls,markers,removals = [],[],[],[]
    for run in (a,b):
        lines = (run/'native.log').read_text(errors='replace').splitlines()
        marginal_lists.append(parse_marginal(lines,lo,hi))
        n,_ = native_metrics(native_samples(lines,lo,hi))
        overalls.append({r['source_ns']:r for r in n})
        markers.append(scan_markers(lines,lo,hi))
        removals.append(removal_trace(lines,lo,hi))
    left,right = marginal_lists
    ticks = sorted(left.keys()&right.keys())
    structure = dict(same_marginal_ticks=left.keys()==right.keys(),matching_ticks=len(ticks),
                     differing_by_field={k:sum(left[t][k]!=right[t][k] for t in ticks) for k in COUNTS})
    if switch=='STAGE2_B0_MARGINAL_AFFECTED_CACHE':
        if markers[0] or not any(x[3]>0 for x in markers[1].values()):
            raise ValueError('cache was not isolated or did not actually skip a scan')
        structure['cache_markers'] = dict(marked_calls=len(markers[1]),
                                          retiring_calls=sum(x[1]>0 for x in markers[1].values()),
                                          fallbacks=sum(not x[0] for x in markers[1].values()),
                                          skipped_scans=sum(x[3] for x in markers[1].values()))
    if switch=='STAGE2_B0_MARGINAL_FAST_REMOVAL':
        if [flags for _,flags in removals]!=[{0},{1}] or not all(x for x,_ in removals):
            raise ValueError('missing fast-removal activation or timing evidence')
    if all(x for x,_ in removals):
        structure['remove_observations'] = dict(
            a=removal_summary(removals[0][0]), b=removal_summary(removals[1][0]),
            paired_deltas_ms=comparison_delta(removals[0][0],removals[1][0],
                                                ('ceres_residual_ns','ceres_parameter_ns'),1e6))
    timing = {label:marginal_audit(r) for label,r in (('a',a),('b',b))}
    peak = {label:json.loads((r/'summary.json').read_text()).get('native_peak_rss_kib')
            for label,r in (('a',a),('b',b))}
    return dict(source=str(source),same_binary=cmds[0]['candidate_sha256'],candidate_switch=switch,
                a=str(a),b=str(b),outputs=compare_states(*p,*q),structure=structure,timing=timing,
                native_peak_rss_kib=peak,
                paired_marginal_deltas_ms=comparison_delta(left,right,('total_ns','landmark_scan_ns'),1e6),
                paired_native_deltas_ms=comparison_delta(*overalls,('ingest_to_publish_ms','marginal_ms'),1.))


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('baseline',type=Path)
    cli.add_argument('candidate',type=Path)
    cli.add_argument('--switch',help='omit for same-condition A/A')
    args=cli.parse_args()
    print(json.dumps(audit(args.baseline.resolve(),args.candidate.resolve(),args.switch),
                     indent=2,allow_nan=False))
