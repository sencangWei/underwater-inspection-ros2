"""Isolated point-of-view depth control. Ideal depth never enters the ROS graph."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
import sqlite3

import cv2
import numpy as np

from audit_b0_pipe_native import CertifiedSpace, coverage
from guarded_stereo_rays import DEPTH_LIMIT_M
from pipe_ideal_scene import load_scene
from pipe_view_coverage import ALTERNATE_GOAL_NED, PIPE_PROBES_NED, classify_depth_support
from reconstruct_stereo_surface import DEPTH_RANGE_M, PATCH_STEP_PX, cloud_xyz, read_poses, read_views
from run_b0_guarded_stereo_rays import CLEARANCE_M, fusion, planning_volume, to_world
from score_surface_reconstruction import truth_at, truth_poses
from stereo_rig import read_stereo_rig


PROBES = {**PIPE_PROBES_NED, 'alternate_upper_goal': ALTERNATE_GOAL_NED}


def sampled_counts(left_depth, measured, fb, w):
    v,u = np.mgrid[0:left_depth.shape[0]:PATCH_STEP_PX,0:w:PATCH_STEP_PX]
    left,stereo = left_depth[v,u], measured[v,u]
    hit = np.isfinite(left)
    near = hit & (left<DEPTH_RANGE_M[0])
    inside = hit & ~near & (left<=DEPTH_LIMIT_M)
    effective = np.divide(fb,left,out=np.full_like(left,np.inf),where=inside)
    binocular = inside & (u-effective>=0.)
    in_range_stereo = (stereo>0.) & (stereo<=DEPTH_LIMIT_M)
    pair = binocular & in_range_stereo
    return Counter(sampled=left.size, no_left_surface=int((~hit).sum()),
                   left_surface_too_near=int(near.sum()), ideal_left_in_range=int(inside.sum()),
                   ideal_left_plus_right_frustum=int(binocular.sum()),
                   ideal_frustum_but_no_stereo_depth=int((binocular & ~in_range_stereo).sum()),
                   both_valid=int(pair.sum())), np.abs(left[pair]-stereo[pair])


def ideal_views(source, views, poses, raw, scene, baseline):
    mounts,_ = read_stereo_rig(source/'config_snapshot/robot.scn')
    truth = truth_poses(raw)
    gauge, offset = to_world(poses,views[0].tick,truth)
    total = Counter()
    errors, drift, generated = [],[],[]
    directions = {}
    for view in views:
        h,w = view.depth.shape
        key = (view.k,h,w)
        if key not in directions:
            v,u = np.indices((h,w))
            directions[key] = cloud_xyz(np.ones(h*w),u.ravel(),v.ravel(),view.k)
        q,p = truth_at(truth,view.tick)
        eye = p+q.apply(mounts['left'].position)
        orientation = q*mounts['left'].rotation
        drift.append((np.linalg.norm(gauge.apply(view.center)+offset-eye),
                      np.rad2deg((orientation.inv()*gauge*view.rotation).magnitude())))
        optical = directions[key]
        ideal = scene.first_hits(eye,orientation.apply(optical),DEPTH_LIMIT_M).reshape(h,w)
        fb = view.k[0]*baseline
        counts, err = sampled_counts(ideal,view.depth,fb,w)
        total.update(counts)
        errors.append(err)

        # Exact right-eye occlusion is evaluated on the pixels actually used by
        # the mapper. The dense left image remains the explicit optimistic
        # rendering arm, including for its cross-frame projection lookups.
        v,u = np.mgrid[0:h:PATCH_STEP_PX,0:w:PATCH_STEP_PX]
        z = ideal[v,u]
        in_range = np.isfinite(z) & (z>=DEPTH_RANGE_M[0]) & (z<=DEPTH_LIMIT_M)
        disp = np.divide(fb,z,out=np.full_like(z,np.inf),where=in_range)
        ids = in_range & (u-disp>=0.)
        if ids.any():
            optical_rt = cloud_xyz(np.ones(ids.sum()),u[ids]-disp[ids],v[ids],view.k)
            right_eye = p+q.apply(mounts['right'].position)
            right_z = scene.first_hits(right_eye,orientation.apply(optical_rt),DEPTH_LIMIT_M+.025)
            covisible = np.isfinite(right_z) & (np.abs(right_z-z[ids])<=.025)
            real = view.depth[v[ids],u[ids]]
            total['ideal_binocular_first_hit_agrees'] += int(covisible.sum())
            total['ideal_binocular_but_no_stereo_depth'] += int(
                (covisible & ((real<=0.) | (real>DEPTH_LIMIT_M))).sum())
        clean = np.where(np.isfinite(ideal) & (ideal>=DEPTH_RANGE_M[0]) &
                         (ideal<=DEPTH_LIMIT_M),ideal,0.).astype(np.float32)
        generated.append(replace(view,depth=clean))
    errors = np.concatenate(errors)
    return generated, dict(ray_counts=dict(total),
                           measured_vs_left_ideal_abs_depth_p95_m=float(np.percentile(errors,95)) if len(errors) else None,
                           same_source_stamp_pose_delta_p95=dict(zip(
                               ('camera_center_m','camera_angle_deg'),np.percentile(drift,95,axis=0).tolist())))


def assess_volume(vol):
    cert = CertifiedSpace(vol,CLEARANCE_M)
    start,old_goal = (PROBES[name] for name in ('upper_start','upper_goal'))
    lower_start,lower_goal = (PROBES[name] for name in ('lower_start','lower_goal'))
    queries = {
        'old_goal_3d': (start,old_goal,False),
        'alternate_goal_same_depth': (start,ALTERNATE_GOAL_NED,True),
        'alternate_goal_3d': (start,ALTERNATE_GOAL_NED,False),
        'same_depth_below_pipe': (lower_start,lower_goal,True),
    }
    samples = coverage(vol,PROBES.values())
    samples['endpoints'] = dict(zip(PROBES,samples['endpoints']))
    results = {}
    for name,(a,b,fixed) in queries.items():
        path = cert.plan(a,b,fixed_depth=fixed)
        results[name] = dict(result='ROUTE' if path else 'STOP',
                             endpoints_certified=(cert.contains(a),cert.contains(b)),
                             path_ned_m=path)
    return dict(certified_voxels=int(cert.safe.sum()),coverage=samples,queries=results)


def assess_arm(views, baseline, out, label):
    grids,_,_ = fusion(views,baseline,voxel_end_reserve=True)
    report = {}
    for state,grid in (('single_view',grids[0]),('guarded',grids[-1])):
        volume = planning_volume(grid,guarded=state=='guarded')
        volume.write(out/f'{label}_{state}_diagnostic.npz','isolated depth comparison, never planning input')
        report[state] = assess_volume(volume)
    return report


def probe_support(views, baseline):
    return {name:dict(Counter(classify_depth_support(view,q,baseline) for view in views))
            for name,q in PROBES.items()}


def audit(source, out):
    status = json.loads((source/'summary.json').read_text())
    if (status.get('case')!='B0' or status.get('feedback_source')!='svin2' or
            not source.name.startswith('B0_svin2_cross_pipe_survey_') or
            not all(status.get(key) is True for key in ('completed','capture_complete','trial_run_completed'))):
        raise ValueError('requires a complete estimate-feedback B0 cross-pipe recording')
    cfg = source/'config_snapshot'
    world = cfg/'world.scn'
    scene = load_scene(world)
    (raw,) = (source/'raw').glob('*.db3')
    cv2.setNumThreads(2)
    counts = Counter()
    with sqlite3.connect(raw.resolve().as_uri()+'?mode=ro',uri=True) as db:
        poses = read_poses(db)
        measured,baseline = read_views(db,poses,cfg/'robot.scn',counts,orientation_min=.65)
    if len(measured)<3:
        raise ValueError('insufficient calibrated optical views')
    out.mkdir()
    (out/'stamps.json').write_text(json.dumps([v.tick for v in measured])+'\n')
    print(f'{len(measured)} exact paired views, scoring measured arm',flush=True)
    result = dict(
        scope='software geometry depth control only; never enters sensor, planning or control topics',
        source=str(source), world=str(world), depth_range_m=(DEPTH_RANGE_M[0],DEPTH_LIMIT_M),
        clearance_required_m=CLEARANCE_M, views=len(measured), baseline_m=baseline,
        ideal_pose='first rendered hit at actual per-stamp simulator camera pose; mapped using the same admitted estimate pose',
        ideal_geometry_includes_texture_or_turbidity=False, publishes_ros=False,
        measured_stereo_counts=dict(counts), measured_probe_support=probe_support(measured,baseline))
    result['measured'] = assess_arm(measured,baseline,out,'measured')
    print('rendering ideal optical depth at the recorded camera stamps',flush=True)
    ideal,diagnostic = ideal_views(source,measured,poses,raw,scene,baseline)
    result.update(ideal_probe_support=probe_support(ideal,baseline),depth_control_diagnostic=diagnostic)
    print('scoring ideal arm in the same estimated mapping gauge',flush=True)
    result['ideal'] = assess_arm(ideal,baseline,out,'ideal')
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=lambda p:Path(p).resolve())
    parser.add_argument('output',type=lambda p:Path(p).resolve())
    args=parser.parse_args()
    failed=args.output.with_name(args.output.name+'_failed')
    if args.output.exists() or failed.exists():
        parser.error('choose a new evidence directory')
    try:
        audit(args.source,args.output)
    except Exception:
        if args.output.exists():
            args.output.rename(failed)
        raise
