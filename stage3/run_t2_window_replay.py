"""Replay unchanged T2 sensor packets on isolated estimator settings."""

import argparse
import ast
from collections import Counter
from contextlib import closing
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import sqlite3
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import String


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'stage2'))
from run_b0_vio_smoke import CAMERAS, FORBIDDEN, IMU, ODOM, RELATIVE_TOPIC, stamp_ns, stop


DEPTH = '/stage2/feedback/svin2_pressure'
QUALITY = '/stage2_vio/stage2_state_quality'
ALLOWED = (*CAMERAS, IMU, DEPTH, RELATIVE_TOPIC, '/clock')
MAPPING_SENSORS = ('/bluerov2/stereo/left/camera_info', '/bluerov2/stereo/right/camera_info',
                   '/bluerov2/msis/last_beam')
NATIVE = ROOT/'.local/stage2-svin2-acceptance/install/lib/okvis_ros/okvis_node'
PASS_ENV = dict(STAGE2_PUBLISH_COVARIANCE='1', STAGE2_VIO_STARTUP_MODE='supported_stationary',
                STAGE2_DEPTH_FACTOR_TRACE='1', STAGE2_MSIS_TRACE='1', STAGE2_RELATIVE_XY_STREAM='1',
                STAGE2_RELATIVE_XY_MODE='on', STAGE2_VIO_FAIL_CLOSED_TEMPORAL='1',
                STAGE2_VIO_RANSAC_BUDGET_GATE='1', STAGE2_VIO_BENCH_PINNED='verified_fixture_prefix_3s',
                STAGE2_VIO_LM='1', STAGE2_HORIZONTAL_MARGINALS='1',
                STAGE2_SQRT_BACKWARD_RANK='1', STAGE2_SQRT_TARGET_QR='1')
SOURCE_PROFILE = dict(ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
HUBER_ENV = 'STAGE2_RELATIVE_XY_HUBER_SIGMA'
ATTRIBUTION_ENV = 'STAGE2_RELATIVE_XY_ATTRIBUTION'
ATTRIBUTION_GROUP_ENV = 'STAGE2_RELATIVE_XY_ATTRIBUTION_GROUPS'


def packet_payloads(bag):
    (db,) = bag.glob('*.db3')
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro', uri=True)) as conn:
        return [deserialize_message(buf, String).data for (buf,) in conn.execute(
            'SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY id',
            (RELATIVE_TOPIC,))]


def node_decisions(text, packets, start, end):
    decisions = {}
    for kind, line in re.findall(r'\[STAGE2_RELATIVE_XY_(FACTOR|REJECT|POST|PROBE)\] ([^\n]+)', text):
        fields = dict(v.split('=', 1) for v in line.split() if '=' in v)
        pair = tuple(int(fields[k]) for k in ('reference_ns', 'moving_ns', 'available_ns'))
        if kind == 'POST':
            if pair not in decisions or decisions[pair][0] != 'FACTOR':
                raise ValueError(f'native post without factor for {pair}')
            decisions[pair][1].update(fields)
            continue
        if pair in decisions:
            raise ValueError(f'duplicate native decision for {pair}')
        decisions[pair] = (kind, fields)
    result = []
    for data in packets:
        ref, moving, available = map(int, data.split()[:3])
        if not start <= ref < moving <= end:
            continue
        kind, fields = decisions.get((ref, moving, available), ('NOT_PROCESSED', {}))
        frame = int(fields['frame_ns']) if 'frame_ns' in fields else None
        def fit_error(x, y):
            if x not in fields or y not in fields:
                return None
            return float(np.hypot(float(fields[x])-float(fields['dx_m']), float(fields[y])-float(fields['dy_m'])))
        result.append(dict(moving_task_s=(moving-start)/1e9, reference_ns=ref, moving_ns=moving,
                           available_ns=available, frame_ns=frame,
                           reference_age_s=(frame-ref)/1e9 if frame is not None else None,
                           decision=kind, reason=fields.get('reason'),
                           pre_fit_error_m=fit_error('pre_predicted_x_m','pre_predicted_y_m'),
                           post_fit_error_m=fit_error('predicted_x_m','predicted_y_m'),
                           sigma_m=float(fields['sigma_m']) if 'sigma_m' in fields else None,
                           huber_delta_sigma=(float(fields['huber_cutoff_sigma'])
                                              if 'huber_cutoff_sigma' in fields else None),
                           reference_bracket_ns=[int(fields[k]) for k in ('ref_lo_ns','ref_hi_ns') if k in fields]))
    return result


def stats(rows):
    return dict(n=len(rows), median_ms=float(np.median(rows)), p95_ms=float(np.percentile(rows,95))) if rows else dict(n=0)


def experiment_binary(manifest, source_hash):
    info = json.loads(manifest.read_text())
    if info['passed'] is not True or info['baseline_preserved_sha256'] != source_hash:
        raise ValueError('experiment build baseline differs from the frozen capture')
    binary = Path(info['candidate']).resolve(strict=True)
    digest = sha256(binary.read_bytes()).hexdigest()
    if binary.samefile(NATIVE) or digest == source_hash or digest != info['candidate_sha256']:
        raise ValueError('experiment requires its distinct and verified candidate executable')
    return binary, digest


def huber_proof_errors(decisions, expected):
    if not decisions or any(d['decision'] != 'FACTOR' for d in decisions):
        return ['candidate did not attach every frozen task factor']
    if any(d['huber_delta_sigma'] != expected or d['sigma_m'] != .08 for d in decisions):
        return ['candidate logs did not verify the requested cutoff and unchanged measurement sigma']
    if any(not all(v is not None and np.isfinite(v) for v in (d['pre_fit_error_m'], d['post_fit_error_m']))
           for d in decisions):
        return ['candidate missing native before/after residual evidence']
    if any(d['frame_ns'] is None or not d['reference_ns'] < d['moving_ns'] <= d['available_ns'] <= d['frame_ns']
           for d in decisions):
        return ['candidate had a noncausal factor attachment']
    return []


def marginal_environment(mode):
    env = PASS_ENV.copy()
    if mode in ('full', 'full-target-qr'):
        del env['STAGE2_HORIZONTAL_MARGINALS'], env['STAGE2_SQRT_TARGET_QR']
        env['STAGE2_SQUARE_ROOT_COVARIANCE'] = '1'
        if mode == 'full-target-qr':
            env['STAGE2_SQRT_FULL_TARGET_QR'] = '1'
    elif mode not in (None, 'horizontal'):
        raise ValueError('unknown marginal replay mode')
    return env


def replay_binary_hash(installed, captured, paired_sha=None):
    actual = sha256(installed.read_bytes()).hexdigest()
    if paired_sha is not None:
        if actual != paired_sha or actual == captured:
            raise ValueError('paired replay requires an explicitly verified different native hash')
    elif actual != captured:
        raise ValueError('installed native executable differs from the capture')
    return actual


def validate_paired_profile(mode, paired_sha, binary, relative_mode, sonar_ab, mapping_input,
                            frozen_config, isolated_experiment):
    if sonar_ab and (mode != 'full-target-qr' or mapping_input or isolated_experiment):
        raise ValueError('sonar A/B requires isolated frozen full target QR, without mapping or other probes')
    if ((paired_sha is None) != (mode is None)
            or (binary is not None and paired_sha is None)
            or (mode == 'full-target-qr' and binary is None)
            or (mapping_input and mode != 'full-target-qr')
            or (paired_sha is not None and (not frozen_config or isolated_experiment
                or relative_mode not in (('on', 'off') if sonar_ab else ('on',))))):
        raise ValueError('paired replay requires the frozen 20-frame profile and exactly the selected A/B switch')


def replay(source, out, frames, relative_mode='on', solver_trace=False, solver_iterations=None,
           huber_build=None, huber_sigma=None, attribution_build=None, without_bench_pin=False,
           reprojection_build=None, observer_setup=None, paired_sha=None, paired_marginals=None,
           paired_binary=None, mapping_input=False, paired_sonar_ab=False):
    bag = source/'raw'
    frozen = (source/'config_snapshot/svin2-application.yaml').read_text()
    cfg, count = re.subn(r'(?m)^numImuFrames: (20|24)$', f'numImuFrames: {frames}', frozen)
    if count != 1:
        raise ValueError('expected exactly one recorded 20/24-frame setting')
    if solver_iterations is not None:
        cfg, count = re.subn(r'(?m)^  maxIterations: 10$', f'  maxIterations: {solver_iterations}', cfg)
        if count != 1:
            raise ValueError('expected the recorded 10 solver iterations')
    original = (source/'run.log').read_text()
    cmd = ast.literal_eval(next(x.removeprefix('START svin2 ') for x in original.splitlines()
                                if x.startswith('START svin2 ')))
    captured_hash = json.loads((source/'summary.json').read_text())['svin2_sha256']
    manifest = huber_build or attribution_build or reprojection_build
    validate_paired_profile(paired_marginals, paired_sha, paired_binary, relative_mode,
                            paired_sonar_ab, mapping_input, frames == 20 and cfg == frozen,
                            bool(manifest or solver_trace or without_bench_pin))
    run_native = paired_binary if paired_binary is not None else NATIVE
    installed_hash = replay_binary_hash(run_native, captured_hash, paired_sha)
    binary, binary_hash = experiment_binary(manifest, captured_hash) if manifest else (run_native, installed_hash)
    packets = packet_payloads(bag)
    if not packets:
        raise ValueError('recording has no frozen acoustic packets')
    out.mkdir(parents=True)
    snap = out/'config_snapshot'
    snap.mkdir()
    (snap/'svin2-application.yaml').write_text(cfg)
    shutil.copy2(__file__, snap/'run_t2_window_replay.py')
    if manifest:
        shutil.copy2(manifest, snap/'native-build.json')
    native_index = next(i for i, arg in enumerate(cmd) if Path(arg).name == NATIVE.name)
    cmd[native_index] = str(binary)
    cmd = [f'config_filename:={snap/"svin2-application.yaml"}' if x.startswith('config_filename:=') else x
           for x in cmd]
    from feedback_contract import SOURCE_PRESSURE
    play = ['ros2','bag','play',str(bag),'--delay','1','--disable-keyboard-controls','--topics',*ALLOWED]
    if paired_sha is not None:
        play.append(SOURCE_PRESSURE)
    if mapping_input:
        play.extend(MAPPING_SENSORS)
    stage2 = ROOT/'.local'
    libs = [stage2/'stage2-svin2-acceptance/build',
            stage2/'stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib']
    pass_env = {**marginal_environment(paired_marginals), 'STAGE2_RELATIVE_XY_MODE': relative_mode}
    if solver_trace:
        pass_env['STAGE2_VIO_SOLVER_TRACE'] = '1'
    if huber_sigma is not None:
        pass_env[HUBER_ENV] = str(huber_sigma)
    if attribution_build:
        pass_env[ATTRIBUTION_ENV] = '1'
        if json.loads(attribution_build.read_text()).get('group_audit') is True:
            pass_env[ATTRIBUTION_GROUP_ENV] = '1'
    if without_bench_pin:
        pass_env.pop('STAGE2_VIO_BENCH_PINNED')
    ambient = {k:v for k,v in os.environ.items() if paired_sha is None or not k.startswith('STAGE2_')}
    env = {**ambient, **pass_env, 'LD_LIBRARY_PATH': ':'.join([*map(str,libs), os.environ.get('LD_LIBRARY_PATH','')])}
    runtime_lib = libs[0]/'libokvis_ros__rosidl_typesupport_cpp.so'
    (out/'command.json').write_text(json.dumps(dict(native=cmd, player=play, window=frames, environment=pass_env,
                                                  capture=str(source), binary_sha256=binary_hash,
                                                  capture_binary_sha256=captured_hash, paired_marginals=paired_marginals,
                                                  paired_sonar_ab=paired_sonar_ab,
                                                  config_sha256=sha256(cfg.encode()).hexdigest(),
                                                  native_typesupport_sha256=sha256(runtime_lib.read_bytes()).hexdigest()
                                                  if paired_sha is not None else None), indent=2)+'\n')
    events = [json.loads(line) for line in (source/'pilot.jsonl').read_text().splitlines()]
    start = next(e['source_ns'] for e in events if e['event']=='task_started')
    end = next(e['source_ns'] for e in events if e['event'] in ('run_failed','task_finished'))
    rclpy.init()
    obs = rclpy.create_node('t2_window_replay_audit')
    observed, qualities, odoms, clocks, poses = [], [], [], [], []
    obs.create_subscription(String, RELATIVE_TOPIC, lambda m: observed.append(m.data), 32)
    shadow, admissions = None, []
    if paired_sha is not None:
        from feedback_contract import FeedbackContract, RawPressure
        from feedback_contract_node import to_raw
        shadow = FeedbackContract('svin2', allow_status_covariance=True,
                                  horizontal_marginals=paired_marginals=='horizontal')
        obs.create_subscription(FluidPressure, SOURCE_PRESSURE, lambda m: shadow.observe_pressure(
            RawPressure(stamp_ns(m.header.stamp),m.header.frame_id,m.fluid_pressure,m.variance),time.monotonic_ns()),
            qos_profile_sensor_data)
    def capture_quality(m):
        row, now = json.loads(m.data), time.monotonic_ns()
        qualities.append(row)
        if shadow is not None:
            shadow.observe_status('svin2', row, now)
    obs.create_subscription(String, QUALITY, capture_quality, 64)
    def capture_pose(m):
        tick = stamp_ns(m.header.stamp)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        odoms.append((tick, time.monotonic_ns()))
        poses.append((tick, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        if shadow is not None:
            shadow.observe_odom('svin2', to_raw(m), odoms[-1][1])
    obs.create_subscription(Odometry, ODOM, capture_pose, qos_profile_sensor_data)
    def capture_clock(m):
        tick, now = stamp_ns(m.clock), time.monotonic_ns()
        clocks.append((tick, now))
        if shadow is not None:
            shadow.observe_clock(tick, now)
    obs.create_subscription(Clock, '/clock', capture_clock, qos_profile_sensor_data)
    if observer_setup is not None:
        observer_setup(obs)
    native = player = None
    wall_start = wall_end = cpu_seconds = None
    errors = []
    with (out/'node.log').open('x') as nl, (out/'player.log').open('x') as pl:
        try:
            native = subprocess.Popen(cmd, env=env, stdout=nl, stderr=subprocess.STDOUT, start_new_session=True)
            last_shadow_ns = 0
            def spin():
                nonlocal last_shadow_ns
                rclpy.spin_once(obs, timeout_sec=.02)
                now = time.monotonic_ns()
                if shadow is not None and now-last_shadow_ns >= 20_000_000:
                    last_shadow_ns = now
                    verdict = shadow.evaluate(now)
                    admissions.append(dict(verdict.status, odometry_published=False, shadow_only=True,
                                           would_publish=verdict.odometry is not None))
                if (native.poll() is not None or any(obs.count_publishers(t) for t in FORBIDDEN)
                        or obs.count_publishers('/clock') > 1):
                    raise RuntimeError('unexpected graph publisher or native estimator exit')
            def cpu_time():
                fields = Path(f'/proc/{native.pid}/stat').read_text().rsplit(')',1)[1].split()
                return (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK')
            deadline = time.monotonic()+15
            while not all(any((p.node_namespace,p.node_name)==('/stage2_vio','okvis_node')
                              for p in obs.get_subscriptions_info_by_topic(t))
                          for t in (*CAMERAS, IMU, DEPTH, RELATIVE_TOPIC)):
                spin()
                if time.monotonic() > deadline:
                    raise RuntimeError('native sensor/relative subscriptions did not appear')
            wall_start, cpu_start = time.monotonic(), cpu_time()
            player = subprocess.Popen(play, stdout=pl, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+90
            while player.poll() is None:
                spin()
                if time.monotonic() > deadline:
                    raise RuntimeError('original-rate bag replay exceeded deadline')
            wall_end, cpu_seconds = time.monotonic(), cpu_time()-cpu_start
            if player.returncode:
                raise RuntimeError(f'bag player exit {player.returncode}')
            until = time.monotonic()+2
            while time.monotonic() < until:
                spin()
        except (OSError, RuntimeError) as error:
            errors.append(str(error))
        finally:
            for child in (player, native):
                if child is not None:
                    stop(child)
            obs.destroy_node()
            rclpy.try_shutdown()
    decisions = node_decisions((out/'node.log').read_text(errors='replace'), packets, start, end)
    if not odoms or not clocks:
        errors.append('missing source clock or output positions')
    if packets != observed:
        errors.append(f'frozen packet delivery mismatch: {len(packets)} recorded vs {len(observed)} replayed')
    if huber_sigma is not None:
        errors.extend(huber_proof_errors(decisions, huber_sigma))
    if attribution_build and '[STAGE2_RELATIVE_XY_CERES]' not in (out/'node.log').read_text(errors='replace'):
        errors.append('candidate did not produce the native Ceres graph audit')
    if paired_marginals == 'full-target-qr' and 'STAGE2_COVARIANCE_SQRT_FULL_TARGET_QR enabled=1' not in (
            out/'node.log').read_text(errors='replace'):
        errors.append('candidate did not verify the selected full QR branch')
    if paired_sonar_ab:
        expected, forbidden = ('PROBE', 'FACTOR') if relative_mode == 'off' else ('FACTOR', 'PROBE')
        kinds = {r['decision'] for r in decisions}
        if expected not in kinds or forbidden in kinds:
            errors.append(f'sonar A/B expected {expected} and forbids {forbidden}: {sorted(kinds)}')
    clock_by_source = dict(clocks)
    timing = []
    if clock_by_source:
        ticks = sorted(clock_by_source)
        zero = clock_by_source[ticks[0]]
        for stamp, wall in odoms:
            if start <= stamp <= end and ticks[0] <= stamp <= ticks[-1]:
                acquisition_wall = np.interp(stamp-ticks[0],[t-ticks[0] for t in ticks],
                                             [clock_by_source[t]-zero for t in ticks])
                timing.append(float((wall-zero-acquisition_wall)/1e6))
    with (out/'state-quality.jsonl').open('x') as f:
        for row in qualities:
            f.write(json.dumps(row)+'\n')
    with (out/'odometry-receipt.csv').open('x',newline='') as f:
        cw = csv.writer(f)
        cw.writerow(['source_ns','observer_monotonic_receipt_ns'])
        cw.writerows(odoms)
    with (out/'odometry-pose.csv').open('x', newline='') as f:
        cw = csv.writer(f)
        cw.writerow(['source_ns', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw'])
        cw.writerows(poses)
    if shadow is not None:
        with (out/'shadow-admission.jsonl').open('x') as f:
            for row in admissions:
                f.write(json.dumps(row, allow_nan=False)+'\n')
    summary = dict(passed=not errors, issues=errors, window_frames=frames, relative_mode=relative_mode,
                   paired_sonar_ab=paired_sonar_ab,
                   solver_trace=solver_trace, override_solver_iterations=solver_iterations,
                   experiment_huber_delta_sigma=huber_sigma, experiment_graph_attribution=bool(attribution_build),
                   experiment_reprojection_consistency=bool(reprojection_build),
                   bench_pin_enabled=not without_bench_pin, native_sha256=binary_hash,
                   paired_marginals=paired_marginals, shadow_admission=shadow is not None,
                   all_frozen_packets=len(packets), observed_frozen_packets=len(observed),
                   native_task_decisions=decisions, decisions=dict(Counter(r['decision'] for r in decisions)),
                   covariance=stats([q['covariance_ms'] for q in qualities if start<=q['source_ns']<=end]),
                   clock_to_odometry_observer=stats(timing), native_cpu_s=cpu_seconds,
                   playback_wall_s=wall_end-wall_start if wall_end is not None else None,
                   truth_or_actuation_replayed=False)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    print(json.dumps(summary,indent=2,allow_nan=False),flush=True)
    return int(bool(errors))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--frames', type=int, choices=(20, 24), required=True)
    p.add_argument('--domain',type=int,choices=(220,221),required=True)
    p.add_argument('--relative-mode', choices=('on', 'off'), default='on',
                   help='off receives the same packets and evaluates them as probes only')
    p.add_argument('--solver-trace', action='store_true', help='record native convergence diagnostics')
    p.add_argument('--solver-iterations', type=int, choices=(20,),
                   help='offline sensitivity check, changes the frozen 10-iteration cap only')
    p.add_argument('--huber-build', type=Path, help='manifest of the isolated acoustic factor probe')
    p.add_argument('--huber-sigma', type=int, choices=(1, 3), help='Huber cutoff for the acoustic probe only')
    p.add_argument('--attribution-build', type=Path, help='manifest of the isolated native graph audit')
    p.add_argument('--without-bench-pin', action='store_true',
                   help='offline disable the simulated first three-second bench factor, retaining supported initialization')
    p.add_argument('--reprojection-build', type=Path,
                   help='manifest of the isolated reprojection residual/Jacobian consistency candidate')
    p.add_argument('--paired-native-sha256', help='explicitly pin a new native baseline, not the archived executable')
    p.add_argument('--paired-native-binary', type=Path, help='optional isolated binary used by both paired arms')
    p.add_argument('--mapping-input', action='store_true',
                   help='full-target-QR integration only: also play original camera info and measured sonar beams')
    p.add_argument('--paired-marginals', choices=('horizontal', 'full', 'full-target-qr'),
                   help='new matched-build comparison, never a historical baseline replay')
    p.add_argument('--paired-sonar-ab', action='store_true',
                   help='freeze the full QR profile and change only acoustic factor on/off')
    a = p.parse_args()
    if a.out.exists() or a.out.with_name(a.out.name+'_failed').exists():
        p.error('use a new output name and preserve failed runs')
    if ((a.huber_build is None) != (a.huber_sigma is None)
            or (a.huber_build and (a.frames != 24 or a.relative_mode != 'on' or a.solver_iterations is not None))):
        p.error('use both Huber options with the fixed 24-frame enabled baseline and no iteration override')
    if a.attribution_build and (a.huber_build or a.relative_mode != 'on' or a.solver_iterations is not None):
        p.error('the graph audit cannot be combined with a loss or iteration experiment')
    if a.without_bench_pin and (not a.attribution_build or a.frames != 24):
        p.error('bench pin differential needs the same isolated 24-frame graph audit')
    if a.reprojection_build and (a.huber_build or a.attribution_build or a.frames != 24
                                 or a.relative_mode != 'on' or a.solver_iterations is not None):
        p.error('reprojection differential must use the frozen enabled 24-frame configuration only')
    if ((a.paired_native_sha256 is None) != (a.paired_marginals is None)
            or (a.paired_native_sha256 and not re.fullmatch('[a-f0-9]{64}', a.paired_native_sha256))):
        p.error('paired marginal replay needs both a full SHA-256 and a marginal mode')
    # Exclude unrelated estimator experiment switches inherited from the shell.
    for key in tuple(os.environ):
        if key.startswith('STAGE2_'):
            del os.environ[key]
    os.environ.update(SOURCE_PROFILE, ROS_DOMAIN_ID=str(a.domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT/'stage1/config/fastdds.xml'))
    rc = replay(a.source.resolve(), a.out.resolve(), a.frames, a.relative_mode,
                a.solver_trace, a.solver_iterations, a.huber_build, a.huber_sigma,
                a.attribution_build, a.without_bench_pin, a.reprojection_build,
                paired_sha=a.paired_native_sha256, paired_marginals=a.paired_marginals,
                paired_binary=a.paired_native_binary.resolve() if a.paired_native_binary else None,
                mapping_input=a.mapping_input, paired_sonar_ab=a.paired_sonar_ab)
    if rc:
        a.out.rename(a.out.with_name(a.out.name+'_failed'))
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
