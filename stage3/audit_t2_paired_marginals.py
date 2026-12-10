"""Compare frozen T2 marginal or acoustic-factor modes, with truth scoring after replay."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from audit_t2_replay_ned import NED_FROM_NATIVE, native_pos_and_yaw_to_ned_like
from audit_t2_lateral_capture import aligned_planar_drift
from run_t2_window_replay import ALLOWED, marginal_environment


def jsonlines(path):
    return [json.loads(row) for row in path.read_text().splitlines()]


def timeline(ticks, start, end):
    ticks = sorted(set(ticks))
    gaps = np.diff([start, *ticks, end])
    return dict(count=len(ticks), first_s=(ticks[0]-start)/1e9 if ticks else None,
                last_s=(ticks[-1]-start)/1e9 if ticks else None,
                longest_gap_s=float(max(gaps)/1e9))


def displacement_error_axes(est, ref, reference_path, target=.5, tolerance=.05):
    """Attribute the archived fixed-distance residual to FRD axes."""
    stamps = np.array([s.stamp for s in est],dtype=np.int64)
    t0 = reference_path[0].stamp
    ep,rp = (np.asarray([s.pos for s in rows]) for rows in (est,ref))
    er,rr = (Rotation.from_quat([s.quat for s in rows]) for rows in (est,ref))
    all_pos = np.asarray([s.pos for s in reference_path])
    traveled = np.interp(stamps-t0,[s.stamp-t0 for s in reference_path],
                         np.r_[0.,np.cumsum(np.linalg.norm(np.diff(all_pos,axis=0),axis=1))])
    residuals, endpoints = [], []
    for i,length in enumerate(traveled):
        j = int(np.searchsorted(traveled,length+target))
        if j>=len(traveled):
            break
        if j>i+1 and length+target-traveled[j-1]<traveled[j]-length-target:
            j -= 1
        distance = traveled[j]-length
        if distance<=0 or abs(distance-target)>tolerance or np.any(np.diff(stamps[i:j+1])>250_000_000):
            continue
        residuals.append(er[i].inv().apply(ep[j]-ep[i])-rr[i].inv().apply(rp[j]-rp[i]))
        endpoints.append((int(stamps[i]),int(stamps[j])))
    if not residuals:
        return dict(count=0)
    errors = np.asarray(residuals)
    squared = np.mean(errors**2,axis=0)
    worst = int(np.argmax(np.linalg.norm(errors,axis=1)))
    return dict(count=len(errors), rms_frd_m=np.sqrt(squared).tolist(),
                rms_total_m=float(np.sqrt(sum(squared))),
                worst_pair_stamps_ns=endpoints[worst], worst_residual_frd_m=errors[worst].tolist())


def acoustic_attachment_diagnostics(decisions, start, end):
    rows = [r for r in decisions if r['decision']=='FACTOR'
            and r['frame_ns'] is not None and start<=r['frame_ns']<=end]
    if any(not r['reference_ns'] < r['moving_ns'] <= r['available_ns'] <= r['frame_ns']
           for r in rows):
        raise ValueError('noncausal acoustic factor attachment')
    elapsed = lambda t: (t-start)/1e9
    return dict(attachment_timeline=timeline((r['frame_ns'] for r in rows),start,end),
                applied_factors=[dict(reference_task_s=elapsed(r['reference_ns']),
                                      moving_task_s=elapsed(r['moving_ns']),
                                      available_task_s=elapsed(r['available_ns']),
                                      attached_task_s=elapsed(r['frame_ns']),
                                      pre_fit_m=r['pre_fit_error_m'],post_fit_m=r['post_fit_error_m'])
                                 for r in rows])


def load_arm(run, source, mode, start, end, pressure_topic, *, relative_mode='on', sonar_ab=False):
    command = json.loads((run/'command.json').read_text())
    summary = json.loads((run/'summary.json').read_text())
    player = command['player']
    if (Path(command['capture']).resolve()!=source or Path(player[3]).resolve()!=source/'raw'
            or player[:3]!=['ros2','bag','play'] or player[4:]!=[
                '--delay','1','--disable-keyboard-controls','--topics',*ALLOWED,pressure_topic]
            or command['environment']!={**marginal_environment(mode),'STAGE2_RELATIVE_XY_MODE':relative_mode}
            or command['paired_marginals']!=mode or not summary['passed']
            or summary['relative_mode']!=relative_mode
            or bool(command.get('paired_sonar_ab'))!=sonar_ab
            or bool(summary.get('paired_sonar_ab'))!=sonar_ab
            or command['binary_sha256']!=summary['native_sha256']
            or summary['observed_frozen_packets']!=summary['all_frozen_packets']
            or summary['truth_or_actuation_replayed'] or not summary['shadow_admission']):
        raise ValueError(f'{run} does not prove the declared run conditions')
    with (run/'odometry-pose.csv').open() as stream:
        pose_rows = [r for r in csv.DictReader(stream) if start<=int(r['source_ns'])<=end]
    raw = {int(r['source_ns']): [float(r[k]) for k in ('x_m','y_m','z_m','qx','qy','qz','qw')]
           for r in pose_rows}
    if len(raw)!=len(pose_rows):
        raise ValueError('duplicate source ticks in native pose')
    quality = [r for r in jsonlines(run/'state-quality.jsonl') if start<=r['source_ns']<=end]
    rows = [r for r in jsonlines(run/'shadow-admission.jsonl') if start<=(r['source_ns'] or 0)<=end]
    if not all(r['shadow_only'] and not r['odometry_published'] and not r['truth_comparison']
               and r['feedback_source']=='svin2' for r in rows):
        raise ValueError('not a strictly non-publishing SVIn2 audit')
    ok = [r for r in rows if r['would_publish'] and r['time_status']=='valid' and r['source_ns'] in raw]
    full = {r['source_ns'] for r in ok if r['full_state_valid'] is True
            and r['pose_valid_axes']==list(range(6)) and r['twist_valid_axes']==list(range(6))}
    horizontal = {r['source_ns'] for r in ok if r['horizontal_axes_only'] is True}
    result = dict(
        raw_pose=timeline(raw,start,end), full=timeline(full,start,end),
        horizontal=timeline(horizontal,start,end),
        shadow_evaluation_reasons=dict(Counter(r['reason'] for r in rows)),
        native_quality_sources=dict(Counter(r.get('covariance_source') for r in quality)),
        native_covariance_reported_valid_count=sum(r.get('horizontal_valid') is True for r in quality),
        frozen_packets=summary['observed_frozen_packets'], decisions=summary['decisions'],
        acoustic_reject_reasons=dict(Counter(r.get('reason') for r in summary['native_task_decisions']
                                            if r['decision']=='REJECT')),
        covariance_timing=summary['covariance'], receipt_timing=summary['clock_to_odometry_observer'])
    if sonar_ab:
        expected, forbidden = ('FACTOR','PROBE') if relative_mode=='on' else ('PROBE','FACTOR')
        if not summary['decisions'].get(expected) or summary['decisions'].get(forbidden):
            raise ValueError(f'{run} acoustic mode not confirmed by native diagnostics')
        result['task_acoustic'] = acoustic_attachment_diagnostics(summary['native_task_decisions'],start,end)
    return command, raw, full, horizontal, result


def audit(source, pair, modes=('horizontal','full'), *, sonar_ab=False, reference='sonar-off'):
    # Reuse the archived run's metric definition, not its old estimator stream.
    sys.path.insert(0, str(source.parent))
    from score_closed_loop import (TRUTH, Sample, extract, full_trajectory_metrics, interpolation, timed)
    from feedback_contract import SOURCE_PRESSURE
    events = jsonlines(source/'pilot.jsonl')
    start = next(e['source_ns'] for e in events if e['event']=='task_started')
    end = next(e['source_ns'] for e in events if e['event']=='task_finished')
    labels = (reference,'sonar-on') if sonar_ab else modes
    relative_modes = ('off','on') if sonar_ab else ('on','on')
    arms = [load_arm(pair/label,source,mode,start,end,SOURCE_PRESSURE,
                     relative_mode=relative,sonar_ab=sonar_ab)
            for label,mode,relative in zip(labels,modes,relative_modes)]
    first, second = arms
    for key in ('binary_sha256','native_typesupport_sha256','config_sha256','capture_binary_sha256','player'):
        if not first[0][key] or first[0][key]!=second[0][key]:
            raise ValueError(f'paired source/runtime invariant differs: {key}')
    for mode, arm in zip(modes,arms):
        if arm[2 if mode=='horizontal' else 3]:
            raise ValueError('marginal modes were not isolated')
    if first[4]['frozen_packets'] != second[4]['frozen_packets']:
        raise ValueError('paired acoustic packet delivery differs')
    if sonar_ab:
        def native_argv(command):
            return [v if not v.startswith('config_filename:=') else 'config_filename:=frozen'
                    for v in command['native']]
        if native_argv(first[0]) != native_argv(second[0]):
            raise ValueError('paired native CLI differs beyond the output path')
    gt, _ = timed(extract(source/'raw')[TRUTH])
    t = np.array([s.stamp for s in gt],dtype=np.int64)
    pos = np.asarray([s.pos for s in gt])
    yaw = Rotation.from_quat([s.quat for s in gt]).as_euler('xyz')[:,2]
    common = sorted((first[2]|first[3]) & (second[2]|second[3]))
    for arm in arms:
        if common:
            arr = np.array([arm[1][tick] for tick in common])
            p,y = native_pos_and_yaw_to_ned_like(arr[:,:3],arr[:,3:])
            drift = aligned_planar_drift(t,pos[:,:2],yaw,np.array(common),p[:,:2],y,start)
            arm[4]['shared_xy_rms_m'] = float(np.sqrt(np.mean([r['planar_error_m']**2 for r in drift]))) if drift else None
        if sonar_ab:
            shared = [(tick,interpolation(gt,tick,40_000_000)) for tick in common]
            shared = [(tick,sample) for tick,sample in shared if sample is not None]
            if len(shared)>=3:
                vals = np.array([arm[1][tick] for tick,_ in shared])
                p = NED_FROM_NATIVE.apply(vals[:,:3])
                q = (NED_FROM_NATIVE*Rotation.from_quat(vals[:,3:])).as_quat()
                est = [Sample(tick,'native_ned_like','body_frd',tuple(a),tuple(b),(0.,0.,0.))
                       for (tick,_),a,b in zip(shared,p,q)]
                arm[4]['shared_fixed_distance_rpe_axis_diagnostic'] = displacement_error_axes(
                    est,[sample for _,sample in shared],gt)
        pairs = [(tick,interpolation(gt,tick,40_000_000)) for tick in sorted(arm[2])]
        pairs = [(tick,s) for tick,s in pairs if s is not None]
        if len(pairs)>=3:
            vals = np.array([arm[1][tick] for tick,_ in pairs])
            p = NED_FROM_NATIVE.apply(vals[:,:3])
            q = (NED_FROM_NATIVE*Rotation.from_quat(vals[:,3:])).as_quat()
            est = [Sample(tick,'native_ned_like','body_frd',tuple(a),tuple(b),(0.,0.,0.))
                   for (tick,_),a,b in zip(pairs,p,q)]
            matched = [s for _,s in pairs]
            metrics = full_trajectory_metrics(est,matched,gt,None,start,.5,.05)
            arm[4]['offline_pose_only_metrics'] = {k:metrics[k] for k in ('se3_aligned_ate','rpe_fixed_distance')}
            axes = displacement_error_axes(est,matched,gt)
            whole = metrics['rpe_fixed_distance']['position_m']
            if axes['count']!=whole['count'] or (axes['count'] and not np.isclose(axes['rms_total_m'],whole['rmse'])):
                raise ValueError('axis diagnostic does not reproduce the archived RPE sample set')
            arm[4]['fixed_distance_rpe_axis_diagnostic'] = axes
        arm[4]['full_with_truth_bracket'] = len(pairs)
    return dict(native_sha256=first[0]['binary_sha256'], historical_native_sha256=first[0]['capture_binary_sha256'],
                truth_use='offline scoring only', shadow_admission_only=True, task_s=(end-start)/1e9,
                common_admitted_timeline=timeline(common,start,end), mapping_or_actuation_released=False,
                **{label:arm[4] for label,arm in zip(labels,arms)})


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('capture', type=Path)
    cli.add_argument('pair', type=Path)
    cli.add_argument('output', type=Path)
    modes = cli.add_mutually_exclusive_group()
    modes.add_argument('--full-qr-probe', action='store_true',
                     help='compare full SVD against full target QR on the same isolated candidate binary')
    modes.add_argument('--full-qr-sonar-ab', action='store_true',
                       help='compare acoustic factors off/on with the same full target QR binary')
    cli.add_argument('--reference',choices=('sonar-off','sonar-off-repeat'),default='sonar-off',
                     help='off arm to compare against sonar-on for the full QR acoustic A/B')
    args = cli.parse_args()
    selected = (('full-target-qr','full-target-qr') if args.full_qr_sonar_ab else
                ('full','full-target-qr') if args.full_qr_probe else ('horizontal','full'))
    report = audit(args.capture.resolve(), args.pair.resolve(), selected,
                   sonar_ab=args.full_qr_sonar_ab,reference=args.reference)
    with args.output.open('x') as f:
        f.write(json.dumps(report,indent=2,allow_nan=False)+'\n')
