"""Offline causal T2 #19 scan-to-past-submap comparison, no factor publication."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from itertools import product
import json
import math
from pathlib import Path
import shutil
import sys
from time import perf_counter
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

from run_t2_fs2d_replay import BASE, CASE, ROOT, NS, WALL, file_hash, load_inputs, pair_input


def previous_packet(packets, row):
    """Past observations and their decision must exist before the query anchor."""
    prior = [p for p in packets if p['support_last_ns'] < row['support_first_ns']
             and p['decision_clock_ns'] <= row['reference_ns']]
    return max(prior,key=lambda p:p['decision_clock_ns'],default=None)


def normal_ratio(normals):
    if len(normals) < 3:
        return 0.
    s = np.linalg.svd(normals,compute_uv=False)
    return float(s[-1]/s[0]) if s[0] > 0 else 0.


def persistent_submap(first,second,gate):
    """Keep compatible surfaces seen on both prior traversals, not isolated echoes."""
    if min(len(first.points),len(second.points)) < 3:
        raise ValueError('previous packet has insufficient submap points')
    points,normals = [],[]
    for a,b in ((first,second),(second,first)):
        n = min(6,len(b.points))
        d,i = b.tree.query(a.points,k=n)
        d,i = d.reshape(-1,n),i.reshape(-1,n)
        agree = np.abs(np.einsum('nik,nk->ni',b.normals[i],a.normals)) >= .70
        keep = np.any((d <= gate)&agree,axis=1)
        points.extend(a.points[keep])
        normals.extend(a.normals[keep])
    return np.asarray(points).reshape(-1,2),np.asarray(normals).reshape(-1,2)


def matches(fit, target, data, x, yaw, gate, surfels, *, held=False):
    # x contains the translation at the current reference anchor and velocity,
    # both expressed in the past submap frame. Yaw is measured gyro transport.
    vel = fit.reg.rotate(-yaw)@x[2:]
    cloud = fit.clouds(data,vel,lambda ids: np.ones(len(ids),dtype=bool) if held else ~fit.held_mask(ids),surfels)
    if held:
        cloud = [fit.angular_holdout(c) for c in cloud]
    for moving,seconds in cloud:
        hit = fit.reg.direction(target,moving,np.r_[x[:2],yaw],gate)
        n,t = hit['normals'],seconds[hit['src']]
        yield hit['residual'],np.c_[n,n*t[:,None]],len(moving.points)


def limited(x,max_shift,max_speed):
    return np.linalg.norm(x[:2]) <= max_shift and np.linalg.norm(x[2:]) <= max_speed


def refine(fit,target,data,seed,yaw,dt,shift,surfels):
    x = seed.copy()
    for gate in fit.R['correspondence_gate_m']:
        prior_step = None
        for _ in range(fit.R['maximum_iterations_per_gate']):
            rows = list(matches(fit,target,data,x,yaw,gate,surfels))
            if min(len(r[0]) for r in rows) < 3:
                return None
            err = np.concatenate([r[0] for r in rows])
            jac = np.concatenate([r[1] for r in rows])
            w = np.sqrt(np.minimum(1.,fit.R['huber_transition_m']/np.maximum(np.abs(err),1e-12)))
            step,_,rank,_ = np.linalg.lstsq(jac*w[:,None],-err*w,rcond=1e-7)
            if rank < 4:
                return None
            reversing = prior_step is not None and np.dot(prior_step,step) < 0
            x += step*(.5 if reversing else 1.)
            if not limited(x,shift,fit.POLICY['maximum_horizontal_speed_mps']):
                return None
            if max(np.linalg.norm(step[:2]),np.linalg.norm(step[2:])*dt) <= fit.POLICY['convergence_translation_m']:
                break
            prior_step = step
        else:
            return None
    return x


def rms(rows):
    values = np.concatenate([r[0] for r in rows])
    return float(np.sqrt(np.mean(values**2))) if len(values) else None


def choose(fit,target,data,yaw,anchor_dt,dt,velocity_prior,surfels):
    cap = fit.POLICY['maximum_horizontal_speed_mps']
    shift = min(fit.R['search_maximum_translation_m'],anchor_dt*cap)
    seed_step = fit.R['seed_axis_translation_m']
    gate = fit.R['correspondence_gate_m'][-1]
    candidates = []
    for origin in (np.zeros(2),anchor_dt*velocity_prior):
        for delta in product((-seed_step,0.,seed_step),repeat=2):
            initial = np.r_[origin+delta,velocity_prior if np.any(origin) else np.zeros(2)]
            if not limited(initial,shift,cap):
                continue
            x = refine(fit,target,data,initial,yaw,dt,shift,surfels)
            if x is None:
                continue
            rows = list(matches(fit,target,data,x,yaw,gate,surfels))
            counts = [len(r[0]) for r in rows]
            fractions = [len(r[0])/max(r[2],1) for r in rows]
            ranks = [normal_ratio(r[1][:,:2]) for r in rows]
            err = rms(rows)
            if (min(fractions) < fit.R['minimum_overlap_each_direction'] or
                    min(ranks) < fit.R['minimum_normal_svd_ratio'] or
                    err is None or err > fit.R['maximum_pooled_plane_rms_m']):
                continue
            cost = err+fit.R['overlap_score_penalty_m']*(1.-np.mean(fractions))
            candidates.append((cost,x,counts,ranks))
    if not candidates:
        return None,{'reason':'no_bounded_submap_solution_with_observed_geometry'}
    candidates.sort(key=lambda r:r[0])
    cost,x,counts,ranks = candidates[0]
    report = dict(train_cost_m=float(cost),train_inliers=counts,train_normal_ratios=ranks,
                  acceptable_train_seeds=len(candidates),raw_submap_delta_xy_m=(fit.reg.rotate(-yaw)@x[2:]*dt).tolist())
    for alt_cost,alt,*_ in candidates[1:]:
        if alt_cost-cost > fit.R['ambiguity_delta_score_m']:
            break
        if max(np.linalg.norm(alt[:2]-x[:2]),np.linalg.norm(alt[2:]-x[2:])*dt) > fit.R['ambiguity_translation_m']:
            return None,dict(report,reason='competing_submap_minima')
    hold = list(matches(fit,target,data,x,yaw,gate,surfels,held=True))
    n,err = [len(r[0]) for r in hold],rms(hold)
    report.update(submap_heldout_inliers=n,submap_heldout_rms_m=err)
    if min(n) < fit.POLICY['minimum_heldout_matches_each_direction'] or err is None or err > fit.R['maximum_pooled_plane_rms_m']:
        return None,dict(report,reason='submap_heldout_geometry_rejected')
    return fit.reg.rotate(-yaw)@x[2:],report


def as_cloud(xy,n):
    return SimpleNamespace(points=xy,normals=n,tree=cKDTree(xy) if len(xy) else None)


def trial(rows, pack, scan, imu, solver, source):
    old,fit = solver.old,solver.fit
    ticks = [old.tick(m.header.stamp) for m in imu]
    lever,basis = old.mount(source)
    cal = solver.sim_gyro_calibration(imu,ticks[0])
    if cal is None:
        raise ValueError('frozen startup angular bound unavailable')
    surfels = lambda xy, ids: solver.FastSurfels(xy,ids,old.POLICY['surfel'])
    gate = fit.R['correspondence_gate_m'][-1]
    for row in rows:
        result = {k:row[k] for k in ('reference_id','moving_id','reference_ns','moving_ns','available_ns',
                                   'support_first_ns','support_last_ns')}
        result.update(baseline_status=row['status'],baseline_motion=row.get('T_reference_moving'))
        prior = previous_packet(pack,row)
        if prior is None:
            yield dict(result,status='not_tested',reason='no_independent_past_submap')
            continue
        result.update(submap_reference_id=prior['reference_id'],submap_moving_id=prior['moving_id'],
                      submap_last_beam_ns=prior['support_last_ns'],submap_decision_ns=prior['decision_clock_ns'])
        t0 = perf_counter()
        try:
            raw_map,_,_,_,_ = pair_input(prior,scan,imu,ticks,solver,lever,basis)
            prior_v = np.asarray(prior['local_reference_velocity_mps'])
            faces = [c for c,_ in fit.clouds(raw_map,prior_v,lambda ids: np.ones(len(ids),dtype=bool),surfels)]
            xy,n = persistent_submap(*faces,gate)
            rank = normal_ratio(n)
            result.update(submap_points=len(xy),submap_normal_ratio=rank)
            if rank < fit.R['minimum_normal_svd_ratio']:
                yield dict(result,status='rejected',reason='one_normal_direction_in_past_submap')
                continue
            raw,yaw,dt,common,causal = pair_input(row,scan,imu,ticks,solver,lever,basis)
            t_ref,t_map = row['reference_ns'],prior['reference_ns']
            rotation,_ = old.transport([t_map,t_ref],t_map,[m for m,t in zip(imu,ticks) if t <= row['available_ns']])
            fwd = rotation[1].apply([1.,0.,0.])
            map_yaw = math.atan2(fwd[1],fwd[0])
        except ValueError as exc:
            yield dict(result,status='rejected',reason=str(exc))
            continue
        v,check = choose(fit,as_cloud(xy,n),raw,map_yaw,(t_ref-t_map)/NS,dt,prior_v,surfels)
        result.update(submap_checks=check,elapsed_ms=(perf_counter()-t0)*1e3)
        if v is None:
            yield dict(result,status='rejected',reason=check['reason'])
            continue
        bound = solver.sim_rotation_point_bound(causal,common,t_ref,lever,cal)
        direct = fit.validate(raw,v,dt,surfels,imu_rotation_point_bound_m=bound)
        result.update(original_pair_checks=direct,delta_xy_m=(v*dt).tolist(),gyro_delta_yaw_rad=yaw)
        yield dict(result,status='rejected' if direct['gate_reasons'] else 'passes_local_checks',
                   reason='original_pair_gate' if direct['gate_reasons'] else None)


def score(raw, rows):
    from score_surface_reconstruction import truth_at,truth_poses

    truth = truth_poses(raw)
    for row in rows:
        body,p0 = truth_at(truth,row['reference_ns'])
        _,p1 = truth_at(truth,row['moving_ns'])
        fwd = body.apply([1.,0.,0.])[:2]
        fwd /= np.linalg.norm(fwd)
        xy = np.array([fwd,[-fwd[1],fwd[0]]])@(p1-p0)[:2]
        result = dict(reference_id=row['reference_id'],moving_id=row['moving_id'],status=row['status'],
                      truth_xy_m=xy.tolist())
        if row.get('delta_xy_m') is not None:
            result['pair_error_m'] = float(np.linalg.norm(xy-row['delta_xy_m']))
        yield result


def wall_control(solver):
    import csv

    with (WALL/'selected-scans.csv').open() as f:
        rows = list(csv.DictReader(f))
    clouds = {}
    for name in sorted({r['scan_id'] for r in rows}):
        used = [r for r in rows if r['scan_id']==name and r['x_m'] and r['y_m']]
        cloud = solver.old.Surfels(np.asarray([[float(r['x_m']),float(r['y_m'])] for r in used]),
                                   np.asarray([int(r['bearing_bin']) for r in used]))
        clouds[name] = cloud
    pairs = json.loads((WALL/'baseline.json').read_text())['pairs']
    gate = solver.fit.R['correspondence_gate_m'][-1]
    threshold = solver.fit.R['minimum_normal_svd_ratio']
    results = []
    for p in pairs:
        a,b = p['reference_id'],p['moving_id']
        # Each archived scan was rotated into its own frame. On this
        # nearly parallel-wall control, coordinate-offset uncertainty
        # cannot be used to infer tangential motion. Do not register it.
        xy,n = persistent_submap(clouds[a],clouds[b],gate)
        ratio = normal_ratio(n)
        results.append(dict(reference_id=a,moving_id=b,persistent_points=len(xy),normal_ratio=ratio,
                            rejected_by_rank=ratio<threshold))
    return results


def run(out, *, holdout=False):
    sys.path.insert(0,str(ROOT/'stage2'))
    import ping360_stream as solver

    source = CASE.with_name('T2_svin2_18') if holdout else CASE
    log = source/'ping360.jsonl' if holdout else BASE/'frontend.jsonl'
    capture = json.loads((source/'summary.json').read_text())
    if (capture['case']!='T2' or capture['feedback_source']!='svin2' or not capture['completed']
            or not capture['capture_complete'] or capture['msis_sector_bins']!=[-32,16]
            or not capture['imu_conditioned_msis']):
        raise ValueError('requires a completed T2 estimate-feedback run with the matched acoustic profile')
    cfg = out/'config_snapshot'
    cfg.mkdir()
    for name in ('condition.yaml','robot.scn'):
        shutil.copy2(source/'config_snapshot'/name,cfg/name)
    raw, = (source/'raw').glob('*.db3')
    raw_sha = file_hash(raw)
    if not holdout and raw_sha != (BASE/'config_snapshot/source_bag.sha256').read_text().split()[0]:
        raise ValueError('source hash changed relative to the frozen baseline')
    events = list(map(json.loads,(source/'pilot.jsonl').read_text().splitlines()))
    start,end = (next(m['source_ns'] for m in events if m['event']==e) for e in ('task_started','task_finished'))
    archive = list(map(json.loads,log.read_text().splitlines()))
    config = next(r for r in archive if r['event']=='configured')
    if (config['policy_sha256'] != solver.fit.POLICY_SHA or config['sector_native_bins']!=[-32,16]
            or not config['condition_on_sim_rotation']):
        raise ValueError('original echo/geometry policy differs from the experiment')
    pack = [r for r in archive if r['event']=='published' and r['status']=='accepted']
    rows = [r for r in archive if r['event'] in ('published','rejected')
            and start <= r.get('reference_ns',0) < r.get('moving_ns',0) <= end
            and r.get('available_ns') and r['available_ns'] <= end
            and r['status'] in ('accepted','rejected') and len(r.get('projections',[]))==2
            and all(p['status']=='projection_ready' for p in r['projections'])
            and r.get('reason')!='Held sweep angular-motion guard exceeded']
    scan,imu = load_inputs(raw,solver.old)
    verdict = list(trial(rows,pack,scan,imu,solver,source))
    walls = wall_control(solver)
    summary = dict(scope='offline shadow, no navigation, correlated with its reused past submap',
                   source=str(source),source_svin2_sha256=capture['svin2_sha256'],baseline_log=str(log),
                   raw_sha256=raw_sha,baseline_sha256=file_hash(log),
                   task_start_ns=start,task_end_ns=end,rows=verdict,wall_normal_ratios=walls,
                   wall_threshold=solver.fit.R['minimum_normal_svd_ratio'])
    (out/'blind.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    (out/'score.json').write_text(json.dumps(list(score(raw,verdict)),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out',type=lambda s:Path(s).resolve())
    cli.add_argument('--holdout-18',action='store_true',help='separate original T2 #18 capture, same acoustic profile')
    args = cli.parse_args()
    out = args.out
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        cli.error('use fresh evidence directory')
    out.mkdir()
    try:
        run(out,holdout=args.holdout_18)
    except Exception:
        out.rename(failed)
        raise
