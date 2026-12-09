"""Offline Stage 3 diagnostic. Freeze raw-IMU/pressure estimates, then score with held-back truth."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from t2_planar_sonar_map import read_topic, source_ns


NS = 1_000_000_000
G = 9.81
INIT_NS = NS
MAX_IMU_GAP_NS = 80_000_000
MAX_TRUTH_GAP_NS = 35_000_000
ACCEL_TOLERANCE = 0.35  # m/s^2 from g, heuristic not a motion detector
INIT_GYRO_LIMIT = 0.05  # rad/s
TAU_SECONDS = 2.0


def vec(value):
    return (value.x, value.y, value.z)


def normalized(vector):
    return vector / np.linalg.norm(vector)


def tilt(down):
    """Gravity-only roll and pitch for body FRD, world NED."""
    x, y, z = np.asarray(down).T
    return np.stack((np.arctan2(y, z), np.arctan2(-x, np.hypot(y, z))), axis=-1)


def imu_down(ticks, gyro, accel):
    """Track world down in body coordinates without estimating or using yaw."""
    if len(ticks) < 2 or not np.isfinite(gyro).all() or not np.isfinite(accel).all():
        raise ValueError('invalid raw IMU')
    dt = np.diff(ticks)
    if np.any(dt <= 0) or np.any(dt > MAX_IMU_GAP_NS):
        raise ValueError('raw IMU has repeated, regressed or gapped source stamps')
    i = ticks.searchsorted(ticks[0]+INIT_NS)
    if i == len(ticks):
        raise ValueError('not enough raw IMU for causal initialization')
    quiet = (np.linalg.norm(gyro[:i+1], axis=1) <= INIT_GYRO_LIMIT).all()
    norms = np.linalg.norm(accel, axis=1)
    near_g = np.abs(norms-G) <= ACCEL_TOLERANCE
    if not quiet or not near_g[:i+1].all():
        raise ValueError('fixture initialization interval is not quasi-static')
    down = normalized(-accel[:i+1].mean(axis=0))
    rows = [(down, 0)]
    for j in range(i+1, len(ticks)):
        delta = dt[j-1]/NS
        omega = (gyro[j-1]+gyro[j])*0.5
        predicted = Rotation.from_rotvec(-omega*delta).apply(down)
        gain = -np.expm1(-delta/TAU_SECONDS) if near_g[j] else 0.0
        down = normalized((1-gain)*predicted - gain*accel[j]/max(norms[j], 1e-12))
        rows.append((down, int(near_g[j])))
    return ticks[i:], rows


def contract(source, *, scoring=False):
    snapshot = source/'config_snapshot'
    robot = ET.parse(snapshot/'robot.scn')
    for sensor in (('odometry',) if scoring else ('imu', 'pressure')):
        entry = robot.find(f'.//sensor[@name="{sensor}"]')
        if entry.find('link').get('name') != 'base_link':
            raise ValueError(f'{sensor} does not use the recorded base_link mount')
        origin = entry.find('origin')
        if any(float(x) != 0 for key in ('xyz', 'rpy') for x in origin.get(key).split()):
            raise ValueError(f'non-identity {sensor} mount is outside this audit')
    ocean = ET.parse(snapshot/'world.scn').find('.//ocean')
    if float(ocean.find('waves').get('height')) != 0:
        raise ValueError('a wavy water surface cannot be compared directly to NED z')
    density = float(ocean.find('water').get('density'))
    if not np.isfinite(density) or density <= 0:
        raise ValueError('invalid scenario water density')
    return density


def timeline(messages, frame):
    if not messages or {msg.header.frame_id for msg in messages} != {frame}:
        raise ValueError(f'missing messages or unexpected frame for {frame}')
    ticks = np.array([source_ns(msg.header.stamp) for msg in messages], dtype=np.int64)
    if np.any(ticks <= 0) or np.any(np.diff(ticks) <= 0):
        raise ValueError(f'repeated or regressed sample clock for {frame}')
    return ticks


def write_csv(path, fields, rows):
    with path.open('x', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(fields)
        writer.writerows(rows)


def read_csv(path):
    with path.open(newline='') as handle:
        return list(csv.DictReader(handle))


def dump(path, value):
    with path.open('x') as handle:
        json.dump(value, handle, indent=2, allow_nan=False)
        handle.write('\n')


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze(db, source, out):
    from sensor_msgs.msg import FluidPressure, Imu

    density = contract(source)
    imu = read_topic(db, '/bluerov2/imu', Imu)
    pressure = read_topic(db, '/bluerov2/pressure', FluidPressure)
    raw_ticks = timeline(imu, 'bluerov2/imu')
    ticks, rows = imu_down(raw_ticks, np.array([vec(m.angular_velocity) for m in imu]),
                          np.array([vec(m.linear_acceleration) for m in imu]))
    pressure_ticks = timeline(pressure, 'bluerov2/pressure')
    pascals = np.array([m.fluid_pressure for m in pressure])
    if not np.isfinite(pascals).all() or np.any(pascals <= 0):
        raise ValueError('invalid or non-submerged pressure channel')
    out.mkdir(parents=True)
    attitude_csv = out/'attitude_estimates.csv'
    depth_csv = out/'depth_estimates.csv'
    write_csv(attitude_csv, ('source_ns', 'down_x', 'down_y', 'down_z', 'accel_correction'),
              ((stamp, *down, corrected) for stamp, (down, corrected) in zip(ticks, rows)))
    write_csv(depth_csv, ('source_ns', 'gauge_pressure_pa', 'base_depth_m'),
              zip(pressure_ticks, pascals, pascals/(density*G)))
    dump(out/'frozen.json', dict(
        source=str(source), estimate_inputs=['/bluerov2/imu:angular_velocity,linear_acceleration',
                                            '/bluerov2/pressure:fluid_pressure'],
        truth_accessed=False, simulator_imu_orientation_used=False, density_kg_m3=density,
        gravity_m_s2=G, gravity_filter_tau_s=TAU_SECONDS, init_duration_s=INIT_NS/NS,
        init_gyro_limit_rad_s=INIT_GYRO_LIMIT, accel_magnitude_tolerance_m_s2=ACCEL_TOLERANCE,
        raw_imu_first_sample_ns=int(raw_ticks[0]),
        estimate_first_sample_ns=int(ticks[0]),
        frozen_sha256={f.name: sha256(f) for f in (attitude_csv, depth_csv)}))


def rows_for_scoring(path, window, truth_ticks):
    rows = [r for r in read_csv(path) if window[0] <= int(r['source_ns']) <= window[1]]
    ticks = np.array([int(r['source_ns']) for r in rows], dtype=np.int64)
    right = np.searchsorted(truth_ticks, ticks)
    right_capped = np.minimum(right, len(truth_ticks)-1)
    left = np.maximum(right-1, 0)
    matched = ((truth_ticks[right_capped] == ticks)
               | ((right > 0) & (right < len(truth_ticks))
                  & (truth_ticks[right_capped]-truth_ticks[left] <= MAX_TRUTH_GAP_NS)))
    selected = [r for r, m in zip(rows, matched) if m]
    if not selected:
        raise ValueError(f'no reference coverage for {path}')
    return selected, ticks[matched], len(rows)


def stats(errors):
    return dict(rmse=float(np.sqrt(np.mean(errors**2))), mean=float(np.mean(errors)),
                p95_abs=float(np.percentile(np.abs(errors), 95)), max_abs=float(np.max(np.abs(errors))))


def coverage(ticks, available, window):
    return dict(matched=len(ticks), task_samples=available,
                first_offset_s=(int(ticks[0])-window[0])/NS,
                last_offset_from_end_s=(window[1]-int(ticks[-1]))/NS,
                max_gap_s=float(np.diff(ticks).max()/NS) if len(ticks) > 1 else None)


def score(db, source, out):
    from nav_msgs.msg import Odometry

    spec = json.loads((out/'frozen.json').read_text())
    if spec['source'] != str(source) or any(sha256(out/name) != checksum
                                         for name, checksum in spec['frozen_sha256'].items()):
        raise ValueError('frozen estimate/source integrity check failed')
    events = {r['event']: r['source_ns'] for line in (source/'pilot.jsonl').read_text().splitlines()
              if 'source_ns' in (r := json.loads(line))}
    window = events['task_started'], events['task_finished']
    contract(source, scoring=True)
    truth = read_topic(db, '/bluerov2/odometry', Odometry)
    truth_ticks = timeline(truth, 'world_ned')
    if {r.child_frame_id for r in truth} != {'bluerov2/odometry'}:
        raise ValueError('unexpected truth body frame')
    # Reference interpolation is offline scoring only, never available to the estimator.
    truth_t = (truth_ticks-truth_ticks[0])/NS
    truth_depth = np.array([m.pose.pose.position.z for m in truth])
    orientation = [m.pose.pose.orientation for m in truth]
    rotations = Slerp(truth_t, Rotation.from_quat([(*vec(q), q.w) for q in orientation]))
    attitude, at, na = rows_for_scoring(out/'attitude_estimates.csv', window, truth_ticks)
    depths, dt, nd = rows_for_scoring(out/'depth_estimates.csv', window, truth_ticks)
    down = np.array([[float(row[f'down_{axis}']) for axis in 'xyz'] for row in attitude])
    true_down = rotations((at-truth_ticks[0])/NS).inv().apply([0, 0, 1])
    tilt_error = np.degrees(np.arctan2(np.linalg.norm(np.cross(down, true_down), axis=1),
                                       np.einsum('ij,ij->i', down, true_down)))
    errors = np.degrees((tilt(down)-tilt(true_down)+np.pi) % (2*np.pi)-np.pi)
    depth = np.array([float(row['base_depth_m']) for row in depths])
    reference_depth = np.interp((dt-truth_ticks[0])/NS, truth_t, truth_depth)
    write_csv(out/'attitude_scores.csv', ('source_ns', 'roll_error_deg', 'pitch_error_deg', 'tilt_error_deg'),
              ((stamp, *error, combined) for stamp, error, combined in zip(at, errors, tilt_error)))
    write_csv(out/'depth_scores.csv', ('source_ns', 'estimate_m', 'truth_m', 'error_m'),
              zip(dt, depth, reference_depth, depth-reference_depth))
    dump(out/'summary.json', dict(
        source=str(source), feedback_source='raw_imu_pressure_offline_diagnostic',
        truth_use='offline scoring only, after estimates were frozen and checksummed',
        reference_topic='/bluerov2/odometry', time_window_source_ns=window,
        task_duration_s=(window[1]-window[0])/NS, truth_interpolation_max_gap_s=MAX_TRUTH_GAP_NS/NS,
        attitude_coverage=coverage(at, na, window), pressure_coverage=coverage(dt, nd, window),
        accel_corrected_task_samples=sum(int(r['accel_correction']) for r in attitude),
        roll_error_deg=stats(errors[:, 0]), pitch_error_deg=stats(errors[:, 1]),
        gravity_tilt_error_deg=stats(tilt_error), base_depth_error_m=stats(depth-reference_depth),
        limitations=['No yaw or XY estimate', 'No covariance or runtime feedback validity claim',
                     'Fixture/quasi-static initialization only; no moving-water initialization guarantee',
                     'Acceleration magnitude gating cannot distinguish persistent horizontal acceleration from tilt',
                     'Pressure model is simulator-specific and uses a flat-surface gauge-pressure convention']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('freeze', 'score'))
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    source = args.source.resolve()
    (raw_bag,) = (source/'raw').glob('*.db3')
    with sqlite3.connect(raw_bag.as_uri()+'?mode=ro', uri=True) as db:
        (freeze if args.mode == 'freeze' else score)(db, source, args.out.resolve())


if __name__ == '__main__':
    main()
