"""Compare pinned upstream FS2D seeds with the frozen T2 #19 acoustic replay."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sqlite3
import sys
from time import perf_counter

import cv2
import numpy as np

from t2_planar_sonar_map import NS, ROOT, read_topic


CASE = ROOT/'evidence/phase2/stage2-acceptance-20261208/T2_svin2_19'
BASE = ROOT/'evidence/phase3/T2_svin2_acoustic_replay_01'
WALL = ROOT/'evidence/phase2/msis-observability-20261208/blind-run/wall-01'
SIZE, STEP = 256, .075
CENTER = np.array((SIZE/2, SIZE/2))


def rasterize(xy):
    """Same metric lattice for both views, no auto crop, scaling, or mirrored axes."""
    ix = np.rint(np.asarray(xy)/STEP+CENTER).astype(int)
    if not len(ix) or np.any((ix < 2) | (ix >= SIZE-2)):
        raise ValueError('no points, or echo outside the fixed raster support')
    image = np.zeros((SIZE,SIZE), np.uint8)
    image[ix[:,1],ix[:,0]] = 255
    # Fixed 1-pixel envelope prevents individual quantization holes from
    # dominating a correlation peak; unknown background provides no geometry.
    return cv2.GaussianBlur(image, (7,7), 1.)


def spectral(binary, pair_dir, left, right):
    from fs2d_upstream_runner import run_pair

    pair_dir.mkdir()
    files = [pair_dir/'reference.png',pair_dir/'moving.png']
    for path, points in zip(files,(left,right)):
        if not cv2.imwrite(str(path),rasterize(points)):
            raise ValueError('cannot write FS2D input')
    before = perf_counter()
    run = run_pair(binary,*files,pair_dir/'upstream')
    best = run.get('best_index')
    pick = run['candidates'][best] if best is not None else None
    motion = (None if pick is None else
              dict(xy_m=(STEP*np.asarray(pick['moving_to_reference_xy_px'])).tolist(),
                   yaw_rad=pick['moving_to_reference_yaw_rad']))
    (pair_dir/'fs2d_result.json').write_text(json.dumps(run, indent=2, allow_nan=False)+'\n')
    return motion, best, (perf_counter()-before)*1e3


def load_inputs(raw, old):
    from sensor_msgs.msg import Imu, LaserScan

    with sqlite3.connect(raw.as_uri()+'?mode=ro',uri=True) as db:
        beams = old.native_rows(read_topic(db,old.SONAR,LaserScan))
        imu = read_topic(db,old.IMU,Imu)
    return beams, imu


def attempts(start, end):
    for row in map(json.loads,(BASE/'frontend.jsonl').read_text().splitlines()):
        if row['event'] not in ('published','rejected') or not (
                start <= row.get('reference_ns',0) < row.get('moving_ns',0) <= end):
            continue
        yield row


def pair_input(row, scan, imu, imu_ticks, solver, lever, basis):
    legs = [[b for b in scan if p['used_start_ns'] <= b['stamp_ns'] <= p['used_end_ns']]
            for p in row['projections']]
    # Offline or not, do not read motion acquired after the frozen closing bracket.
    causal = [m for m,t in zip(imu,imu_ticks)
              if row['native_start_ns']-.2*NS <= t <= row['available_ns']]
    fit, old = solver.fit, solver.old
    common,bins = fit.common.common_beams(*legs,old.tick(causal[0].header.stamp),old.tick(causal[-1].header.stamp))
    if len(bins) != row['common_bins']:
        raise ValueError('recreated angular support does not match archive')
    anchors = row['reference_ns'],row['moving_ns']
    data,yaw,_ = fit.joint_beam_geometry(common,anchors,causal,lever,basis)
    return data,yaw,(anchors[1]-anchors[0])/NS,common,causal


def t2_work(binary, out, scan, imu, solver, start, end):
    fit,old = solver.fit,solver.old
    lever,basis = old.mount(CASE)
    surfels = lambda xy, ids: solver.FastSurfels(xy,ids,old.POLICY['surfel'])
    imu_ticks = [old.tick(m.header.stamp) for m in imu]
    gyro_calibration = solver.sim_gyro_calibration(imu,imu_ticks[0])
    if gyro_calibration is None:
        raise ValueError('matching established held-prefix gyro noise bound unavailable')
    reports = []
    for row in attempts(start,end):
        fields = ('reference_id','moving_id','reference_ns','moving_ns','support_first_ns','support_last_ns',
                  'available_ns','decision_clock_ns','common_bins')
        result = {k:row.get(k) for k in fields}
        result.update(baseline_status=row['status'],baseline_reason=row.get('reason'),
                      baseline_motion=row.get('T_reference_moving'),baseline_ms=row.get('fit_wall_ms'))
        reports.append(result)
        projs = row.get('projections',[])
        ready = row.get('available_ns')
        if len(projs)!=2 or not all(p['status']=='projection_ready' for p in projs) or not ready or ready>end:
            result['candidate_result'] = 'not_tested_original_input_not_eligible'
            continue
        if row.get('reason') == 'Held sweep angular-motion guard exceeded':
            result['candidate_result'] = 'not_tested_original_angular_motion_guard'
            continue
        data,yaw,dt,common,causal_imu = pair_input(row,scan,imu,imu_ticks,solver,lever,basis)
        if result['baseline_motion'] is not None and not np.isclose(yaw,result['baseline_motion']['yaw_rad'],atol=1e-7):
            raise ValueError('reconstructed raw IMU warp disagrees with baseline')
        pair = f"{row['reference_id']}-{row['moving_id']}"
        # Both arms already have per-beam gyro deskew in one reference heading.
        # Never use the baseline pair's fitted velocity to build the images.
        images = [xy[~fit.held_mask(ids)] for xy,ids,_ in data]
        result['raster_training_peaks'] = [len(p) for p in images]
        if min(map(len,images)) < 3:
            result['candidate_result'] = 'not_tested_too_few_training_peaks'
            continue
        trial, choice, ms = spectral(binary,out/pair,*images)
        result.update(raw_fs2d=trial,fs2d_choice=choice,fs2d_pair_wall_ms=ms)
        if trial is None:
            result['candidate_result'] = 'no_spectral_candidate'
            continue
        seed = np.asarray(trial['xy_m'])/dt
        if (np.linalg.norm(seed) > fit.POLICY['maximum_horizontal_speed_mps'] or
                np.linalg.norm(seed)*dt > fit.R['search_maximum_translation_m']):
            result['candidate_result'] = 'rejected_original_search_bound'
            continue
        # FS2D only proposes XY. The original raw-gyro yaw, motion model,
        # geometric rank checks and untouched angular hold-out decide validity.
        q = fit.iterate(data,seed,dt,surfels)
        if q is None:
            result['candidate_result'] = 'rejected_original_refiner_did_not_converge'
            continue
        bound = solver.sim_rotation_point_bound(causal_imu,common,row['reference_ns'],lever,gyro_calibration)
        check = fit.validate(data,q,dt,surfels,imu_rotation_point_bound_m=bound)
        result.update(refined_xy_m=(q*dt).tolist(),gyro_relative_yaw_rad=yaw,original_checks=check,
                      candidate_result='rejected_original_geometry' if check['gate_reasons'] else 'passes_local_checks')
    return reports


def wall_work(binary, out, solver):
    reg,old = solver.fit.reg,solver.old
    data = json.loads((WALL/'baseline.json').read_text())
    with (WALL/'selected-scans.csv').open() as raw:
        rows = list(csv.DictReader(raw))
    clouds = {}
    for name in {r['scan_id'] for r in rows}:
        good = [r for r in rows if r['scan_id']==name and r['x_m'] and r['y_m']]
        xy = np.array([[float(r['x_m']),float(r['y_m'])] for r in good])
        ids = np.array([int(r['bearing_bin']) for r in good])
        clouds[name] = xy,old.Surfels(xy,ids)
    result = []
    for n, baseline in enumerate(data['pairs']):
        a,b = baseline['reference_id'],baseline['moving_id']
        trial,_,ms = spectral(binary,out/f'wall_{n}',clouds[a][0],clouds[b][0])
        row = dict(reference_id=a,moving_id=b,fs2d_pair_wall_ms=ms,raw_fs2d=trial,baseline=baseline)
        if trial is not None:
            check,_ = reg.score(clouds[a][1],clouds[b][1],np.r_[trial['xy_m'],trial['yaw_rad']])
            row['original_checks'] = check
        result.append(row)
    return result


def score(raw, blind, out, scan, imu, solver, start, end):
    # Only after all transforms were produced and saved, load truth for scoring.
    from score_surface_reconstruction import truth_at, truth_poses

    truth = truth_poses(raw)
    fit,old = solver.fit,solver.old
    source_rows = {(r['reference_ns'],r['moving_ns']):r for r in attempts(start,end)}
    lever,basis = old.mount(CASE)
    imu_ticks = [old.tick(m.header.stamp) for m in imu]
    cal = solver.sim_gyro_calibration(imu,imu_ticks[0])
    surfels = lambda xy, ids: solver.FastSurfels(xy,ids,old.POLICY['surfel'])
    result = []
    for item in blind:
        if item['baseline_motion'] is None and not item.get('raw_fs2d'):
            continue
        anchor,p0 = truth_at(truth,item['reference_ns'])
        _,p1 = truth_at(truth,item['moving_ns'])
        front = anchor.apply([1.,0.,0.])[:2]
        front /= np.linalg.norm(front)
        xy = np.array([front,[-front[1],front[0]]])@(p1-p0)[:2]
        row = {k:item[k] for k in ('reference_id','moving_id','candidate_result')}
        row['truth_xy_m'] = xy.tolist()
        base = item['baseline_motion']
        if base is not None:
            row['baseline_error_m'] = float(np.linalg.norm(xy-np.array([base['x_m'],base['y_m']])))
        if item.get('raw_fs2d'):
            row['fs2d_raw_error_m'] = float(np.linalg.norm(xy-item['raw_fs2d']['xy_m']))
        if 'refined_xy_m' in item:
            row['fs2d_refined_error_m'] = float(np.linalg.norm(xy-item['refined_xy_m']))
        if base is None and item.get('raw_fs2d'):
            pair = source_rows[item['reference_ns'],item['moving_ns']]
            data,_,dt,common,causal = pair_input(pair,scan,imu,imu_ticks,solver,lever,basis)
            bound = solver.sim_rotation_point_bound(causal,common,item['reference_ns'],lever,cal)
            # Negative scoring probe, never a registration seed, emitted
            # constraint, covariance observation, or source for the filter.
            row['score_checks_at_true_average_motion_not_estimator_input'] = fit.validate(
                data,xy/dt,dt,surfels,imu_rotation_point_bound_m=bound)
        result.append(row)
    (out/'score.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


def file_hash(path):
    digest = sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):
            digest.update(chunk)
    return digest.hexdigest()


def run(binary,out):
    sys.path.insert(0,str(ROOT/'stage2'))
    import ping360_stream as solver

    cfg = out/'config_snapshot'
    cfg.mkdir()
    for name in ('robot.scn','condition.yaml'):
        shutil.copy2(CASE/'config_snapshot'/name,cfg/name)
    events = list(map(json.loads,(CASE/'pilot.jsonl').read_text().splitlines()))
    start,end = (next(m['source_ns'] for m in events if m['event']==event)
                 for event in ('task_started','task_finished'))
    raw, = (CASE/'raw').glob('*.db3')
    scan, imu = load_inputs(raw,solver.old)
    provenance = dict(t2_source=str(CASE),wall_blind_source=str(WALL),binary_sha256=file_hash(binary),
                      baseline_log_sha256=file_hash(BASE/'frontend.jsonl'),raw_bag_sha256=file_hash(raw),
                      wall_input_sha256=file_hash(WALL/'selected-scans.csv'),size=SIZE,metres_per_px=STEP,
                      truth_inputs=False,task_start_ns=start,task_end_ns=end)
    (cfg/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    t2 = t2_work(binary,out,scan,imu,solver,start,end)
    wall = wall_work(binary,out,solver)
    (out/'blind.json').write_text(json.dumps(dict(t2=t2,wall=wall),indent=2,allow_nan=False)+'\n')
    score(raw,t2,out,scan,imu,solver,start,end)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ('binary','out'):
        cli.add_argument(arg,type=lambda s:Path(s).resolve())
    args = cli.parse_args()
    failed = args.out.with_name(args.out.name+'_failed')
    if args.out.exists() or failed.exists():
        cli.error('use a fresh evidence directory')
    args.out.mkdir()
    try:
        run(args.binary,args.out)
    except Exception:
        args.out.rename(failed)
        raise
