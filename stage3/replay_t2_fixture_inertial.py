"""Single-capture MSIS/IMU horizontal integration, no fixture truth in the estimate."""

import argparse
import csv
import json
from pathlib import Path
import sqlite3
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from t2_acoustic_inertial_shadow import parse_pair, vec
from t2_causal_xy import CausalXY, NS, MAX_IMU_STEP
from t2_delayed_map_xy import (ContinuousMapXY, DelayedMapXY,
                               OUTPUT_CORRECTION_MAX_MPS, OUTPUT_CORRECTION_RAMP_S)
from t2_planar_sonar_map import read_topic, source_ns
from run_t2_sector_capture import TOPIC, STATIC_S


def supported_attitude(gyros, specific):
    """Gravity tilt and gyro bias from a verified physical rest segment; yaw is a gauge."""
    gyros, specific = np.asarray(gyros), np.asarray(specific)
    g = specific.mean(axis=0)
    if (len(gyros) < 75 or not np.isfinite(gyros).all() or not np.isfinite(specific).all()
            or not 8. <= np.linalg.norm(g) <= 11.
            or np.linalg.norm(np.std(gyros, axis=0)) > .01
            or np.linalg.norm(np.std(specific, axis=0)) > .2):
        raise ValueError("missing stationary IMU support for gravity and gyro bias")
    down = -g / np.linalg.norm(g)
    forward = np.array([1.,0.,0.])-down[0]*down
    if np.linalg.norm(forward) < .9:
        raise ValueError("cannot initialise from an excessively tilted pose")
    forward /= np.linalg.norm(forward)
    right = np.cross(down, forward)
    return Rotation.from_matrix(np.stack((forward,-right,-down))), gyros.mean(axis=0)


def verify_white_gyro_fixture(env, world):
    """Accept only the model used by the measured Stonefish cadence fixture."""
    if (env.get('capture') != 'actual_stonefish_beam_rendering'
            or env.get('mode') != 'programmed_sensor_fixture'):
        raise ValueError("white gyro mode is restricted to the Stonefish sensor fixture")
    sensors = ElementTree.parse(world).findall(".//animated[@name='t2_sector_fixture']/sensor[@type='imu']")
    if len(sensors) != 1:
        raise ValueError("expected one fixture IMU in the captured scene")
    pub = sensors[0].find('ros_publisher')
    noise = sensors[0].find('noise')
    if (pub is None or pub.get('topic') != TOPIC+'/imu' or noise is None or
            noise.attrib != {'angle': '0.002 0.002 0.002', 'angular_velocity': '0.001 0.001 0.001',
                             'linear_acceleration': '0.005 0.005 0.005'}):
        raise ValueError("world snapshot does not match the verified white-noise-only gyro model")


def run_inertial(imu, fits, start, end, *, white_gyro_fixture=False, estimator=CausalXY):
    stamped = [(source_ns(m.header.stamp), m) for m in imu]
    if any(m.header.frame_id != 't2_sector_fixture/imu' for _,m in stamped):
        raise ValueError("expected body-aligned measured fixture IMU")
    warm = [m for t,m in stamped if start-3*NS <= t < start-NS//4]
    q, warm_mean = supported_attitude([vec(m.angular_velocity) for m in warm],
                                     [vec(m.linear_acceleration) for m in warm])
    # Do not subtract a finite-sample noise mean from a declared zero-bias
    # simulator gyro. This opt-in is not a physical IMU calibration strategy.
    bias = np.zeros(3) if white_gyro_fixture else warm_mean
    motion = [(t,np.asarray(vec(m.angular_velocity))-bias,vec(m.linear_acceleration))
              for t,m in stamped if start <= t <= end]
    packets = sorted([r for r in fits if r['status']=='accepted' and r['decision_clock_ns']<=end],
                     key=lambda r:r['decision_clock_ns'])
    notes = []
    engine = estimator(start, lambda event, **details: notes.append(dict(event=event, **details)))
    states = []
    index = 0
    last_tick = None
    last_gyro = None
    for tick, gyro, accel in motion:
        while index < len(packets) and packets[index]['decision_clock_ns'] <= tick:
            r = packets[index]
            xy = r['T_reference_moving']
            fields = [r[k] for k in ('reference_ns','moving_ns','available_ns','support_first_ns','support_last_ns')]
            engine.feed_pair(parse_pair(' '.join(map(str, [*fields,xy['x_m'],xy['y_m']]))))
            index += 1
        if last_tick is not None:
            if not 0 < tick-last_tick <= MAX_IMU_STEP:
                raise ValueError("unbridged source IMU gap in standalone orientation estimate")
            q = q * Rotation.from_rotvec((last_gyro+gyro)*(.5*(tick-last_tick)/NS))
        engine.feed_attitude(tick,q.as_quat())
        state = engine.feed_imu(tick,gyro,accel)
        if state is not None:
            states.append(state)
        last_tick,last_gyro = tick,gyro
    return states, notes, warm_mean


def truth_score(db, states):
    from nav_msgs.msg import Odometry

    truth = read_topic(db, TOPIC+'/odometry', Odometry)
    if any(m.header.frame_id != 'world_ned' for m in truth):
        raise ValueError("unexpected fixture reference frame")
    by_tick = {source_ns(m.header.stamp):m.pose.pose for m in truth if source_ns(m.header.stamp)>0}
    ticks = np.array(sorted(by_tick),dtype=np.int64)
    origin = states[0].tick
    angles = Rotation.from_quat([[q.x,q.y,q.z,q.w] for q in (by_tick[t].orientation for t in ticks)])
    fwd = Slerp((ticks-origin).astype(float),angles)(0.).apply([1.,0.,0.])
    c,s = fwd[:2]/np.linalg.norm(fwd[:2])
    into_ned = np.array([[c,s],[s,-c]])
    truth_xy = np.array([vec(by_tick[t].position)[:2] for t in ticks])
    times = np.array([s.tick for s in states])
    if ticks[0] > times[0] or ticks[-1] < times[-1]:
        raise ValueError("truth does not bracket the diagnostic output")
    target = np.stack([np.interp(times,ticks,v) for v in truth_xy.T], axis=1)
    target -= target[0]
    fresh = np.array([s.recent_acoustic for s in states])
    result = {}
    for name, pos in [('imu_only',[s.imu_only_position for s in states]),
                      ('causal_xy',[s.position for s in states])]:
        error = np.linalg.norm(np.asarray(pos)@into_ned.T-target, axis=1)
        result[name] = dict(full_rms_m=float(np.sqrt(np.mean(error**2))),
                            fresh_rms_m=float(np.sqrt(np.mean(error[fresh]**2))) if fresh.any() else None,
                            final_error_m=float(error[-1]))
    return result


def main():
    from sensor_msgs.msg import Imu

    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ('capture','score','out'):
        cli.add_argument(arg,type=Path)
    cli.add_argument('--packet-summary',type=Path,
                     help='use rolling packets already accepted from the same captured raw beams')
    cli.add_argument('--evaluate-truth',action='store_true')
    positions = cli.add_mutually_exclusive_group()
    positions.add_argument('--delayed-map-xy',action='store_true',
                           help='evaluate delayed position corrections in the offline map branch')
    positions.add_argument('--continuous-map-xy',action='store_true',
                           help='evaluate delayed map corrections with a bounded causal output')
    cli.add_argument('--white-gyro-fixture',action='store_true',
                     help='use the verified simulated white-noise gyro without subtracting its warm mean')
    args = cli.parse_args()
    env = json.loads((args.capture/'acquisition.json').read_text())
    audit = json.loads((args.score/'summary.json').read_text())
    expected = env['first_observed_clock_ns'] + round(STATIC_S*NS)
    if audit['task_start_ns'] != expected or env['mode'] != 'programmed_sensor_fixture':
        raise ValueError("score and fixture do not describe the same measured task")
    if args.white_gyro_fixture:
        verify_white_gyro_fixture(env,args.capture/'config_snapshot/world.scn')
    fits = [r for r in map(json.loads,(args.score/'staged-registrations.jsonl').read_text().splitlines())
            if 'decision_clock_ns' in r and r.get('status') == 'accepted']
    if args.packet_summary:
        rolling = json.loads(args.packet_summary.read_text())
        if (Path(rolling['capture']).resolve() != args.capture.resolve()
                or (rolling['start_ns'],rolling['end_ns']) != (audit['task_start_ns'],audit['task_end_ns'])):
            raise ValueError("rolling packets use a different source capture or task clock")
        fits = rolling['packets']
    bag, = (args.capture/'raw').glob('*.db3')
    with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro',uri=True) as db:
        imu = read_topic(db,TOPIC+'/imu',Imu)
        estimator, mode = ((ContinuousMapXY, 'continuous_map_xy') if args.continuous_map_xy else
                           (DelayedMapXY, 'delayed_map_xy') if args.delayed_map_xy else
                           (CausalXY, 'continuous_diagnostic'))
        states, notes, warm_mean = run_inertial(imu,fits,audit['task_start_ns'],audit['task_end_ns'],
                                              white_gyro_fixture=args.white_gyro_fixture,
                                              estimator=estimator)
        result = dict(mode='standalone causal MSIS/IMU; static fixture startup; no control',
                      position_mode=mode,
                      scored_with_truth=args.evaluate_truth, samples=len(states),
                      fresh_samples=sum(s.recent_acoustic for s in states),
                      accepted=sum(e['event']=='accepted' for e in notes),
                      stationary_gyro_mean_rps=warm_mean.tolist(),
                      gyro_bias_model='stonefish_declared_zero' if args.white_gyro_fixture else 'warm_mean',
                      stationary_gyro_bias_rps=[0.,0.,0.] if args.white_gyro_fixture else warm_mean.tolist())
        if args.continuous_map_xy:
            result['output_correction'] = dict(position_reconciliation_max_mps=OUTPUT_CORRECTION_MAX_MPS,
                                               ramp_s=OUTPUT_CORRECTION_RAMP_S)
        if args.evaluate_truth:
            result['truth_offline_scoring_only'] = truth_score(db,states)
    args.out.mkdir(parents=True,exist_ok=False)
    with (args.out/'xy.csv').open('x',newline='') as f:
        out = csv.writer(f)
        out.writerow(('source_ns','x_m','y_m','fresh_acoustic','control_valid'))
        out.writerows((s.tick,*s.position,s.recent_acoustic,False) for s in states)
    with (args.out/'acoustic_events.jsonl').open('x') as f:
        for event in notes:
            f.write(json.dumps(event,allow_nan=False)+'\n')
    (args.out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
