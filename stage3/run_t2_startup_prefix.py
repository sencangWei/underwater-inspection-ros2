"""Replay the first few seconds of T2 #07 for startup A/B diagnosis only."""

import argparse
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

from run_t2_window_replay import (
    ALLOWED, CAMERAS, DEPTH, FORBIDDEN, IMU, NATIVE, ODOM, ROOT, SOURCE_PROFILE, stamp_ns, stop,
)


DEFAULT_COMMAND = (ROOT / 'evidence/phase3/t2-acoustic-repair-20261209/next-latency-20261209'
                   / 'with-covariance-01/command.json')
TAGS = re.compile(r'\[(STAGE2_(?:STARTUP[A-Z0-9_]*|VIO_SOLVE|TEMPORAL_VISUAL_GATE|'
                  r'VISUAL_[A-Z0-9_]+|VIO_STARTUP[A-Z0-9_]*|VIO_ROTATION_ONLY_POSE)|'
                  r'T2_STARTUP_(?:MODEL|CANDIDATE|WINNER))\] (.*)')
FIELDS = re.compile(r'\b(\w+)=([^\s]+)')


def audit_rows(log):
    rows = []
    for index, line in enumerate(log.splitlines(), 1):
        match = TAGS.search(line)
        if match:
            fields = dict(FIELDS.findall(match[2]))
            rows.append({'kind': match[1], 'line': index, **fields})
    return rows


def run(args):
    out = args.out.resolve()
    failed = out.with_name(out.name + '_failed')
    if out.exists() or failed.exists():
        raise ValueError('use a new path and preserve prior runs')
    reference_path = args.reference.resolve(strict=True)
    reference = json.loads(reference_path.read_text())
    capture = Path(reference['capture']).resolve(strict=True)
    native = list(reference['native'])
    idx, = [i for i, arg in enumerate(native) if Path(arg).name == NATIVE.name]
    cfg_arg, = [arg for arg in native if arg.startswith('config_filename:=')]
    cfg = Path(cfg_arg.split(':=', 1)[1]).resolve(strict=True)
    binary = args.binary.resolve(strict=True)
    native[idx] = str(binary)
    native = [f'config_filename:={out / "config_snapshot" / cfg.name}' if a == cfg_arg else a
              for a in native]
    player = ['ros2', 'bag', 'play', str(capture / 'raw'), '--delay', '1',
              '--disable-keyboard-controls', '--topics', *ALLOWED]
    pass_env = {k: v for k, v in reference['environment'].items()
                if k.startswith('STAGE2_') and not k.startswith('STAGE2_T2_LATENCY_')}
    pass_env.update(STAGE2_VIO_SOLVER_TRACE='1', STAGE2_VISUAL_ASSOCIATION_TRACE='1',
                    STAGE2_VIO_STARTUP_PROBE_TRACE='1')
    if args.fixed_seed:
        pass_env['STAGE2_VIO_FIXED_SEED'] = '1'
    if args.model_guard:
        pass_env['STAGE2_VIO_STARTUP_MODEL_GUARD'] = '1'
    libs = [ROOT / '.local/stage2-svin2-acceptance/build',
            ROOT / '.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib']
    host_env = {k: v for k, v in os.environ.items() if not k.startswith('STAGE2_')}
    host_env.update(SOURCE_PROFILE, ROS_DOMAIN_ID=str(args.domain),
                    FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'stage1/config/fastdds.xml'))
    env = {**host_env, **pass_env, 'LD_LIBRARY_PATH': ':'.join(
        [*map(str, libs), host_env.get('LD_LIBRARY_PATH', '')])}

    out.mkdir(parents=True)
    snapshot = out / 'config_snapshot'
    snapshot.mkdir()
    shutil.copy2(cfg, snapshot)
    shutil.copy2(reference_path, snapshot / 'reference-command.json')
    (out / 'command.json').write_text(json.dumps(dict(
        capture=str(capture), native=native, player=player, duration_s=args.seconds,
        binary_sha256=sha256(binary.read_bytes()).hexdigest(), ros_domain_id=args.domain,
        environment=pass_env, truth_or_actuation_replayed=False), indent=2) + '\n')

    errors, clocks, poses = [], [], []
    end_ns = None
    os.environ.update({k: host_env[k] for k in (*SOURCE_PROFILE, 'ROS_DOMAIN_ID',
                                               'FASTRTPS_DEFAULT_PROFILES_FILE')})
    rclpy.init()
    obs = rclpy.create_node('t2_startup_prefix_audit')

    def record_clock(msg):
        clocks.append((stamp_ns(msg.clock), time.monotonic_ns()))

    def record_pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses.append((stamp_ns(msg.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    obs.create_subscription(Clock, '/clock', record_clock, qos_profile_sensor_data)
    obs.create_subscription(Odometry, ODOM, record_pose, qos_profile_sensor_data)
    with (out / 'node.log').open('x') as nl, (out / 'player.log').open('x') as pl:
        proc_est = proc_play = None

        def spin():
            rclpy.spin_once(obs, timeout_sec=.02)
            if (proc_est.poll() is not None or any(obs.count_publishers(t) for t in FORBIDDEN)
                    or obs.count_publishers('/clock') > 1):
                raise RuntimeError('unexpected graph publisher or estimator exit')

        try:
            proc_est = subprocess.Popen(native, env=env, stdout=nl, stderr=subprocess.STDOUT,
                                        start_new_session=True)
            deadline = time.monotonic() + 12
            while not all(any((p.node_namespace, p.node_name) == ('/stage2_vio', 'okvis_node')
                              for p in obs.get_subscriptions_info_by_topic(topic))
                          for topic in (*CAMERAS, IMU, DEPTH)):
                spin()
                if time.monotonic() > deadline:
                    raise RuntimeError('estimator sensor subscriptions did not appear')
            proc_play = subprocess.Popen(player, env=host_env, stdout=pl, stderr=subprocess.STDOUT,
                                         start_new_session=True)
            deadline = time.monotonic() + 14
            while end_ns is None or clocks[-1][0] < end_ns:
                spin()
                if clocks and end_ns is None:
                    end_ns = clocks[0][0] + round(args.seconds * 1e9)
                if proc_play.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('bag replay did not reach the source-time cutoff')
            stop(proc_play)
            until = time.monotonic() + .4
            while time.monotonic() < until:
                spin()
        except (OSError, RuntimeError) as exc:
            errors.append(str(exc))
        finally:
            for child in (proc_play, proc_est):
                if child is not None:
                    stop(child)
            obs.destroy_node()
            rclpy.try_shutdown()

    with (out / 'clock-receipt.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('source_ns', 'observer_monotonic_receipt_ns'))
        writer.writerows(clocks)
    with (out / 'odometry-pose.csv').open('x', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('source_ns', 'x_m', 'y_m', 'z_m', 'qx', 'qy', 'qz', 'qw'))
        writer.writerows(poses)
    rows = audit_rows((out / 'node.log').read_text(errors='replace'))
    solves = [row for row in rows if row['kind'] == 'STAGE2_VIO_SOLVE']
    n_poses = len(poses)
    if len(solves) < 2 or n_poses < 2:
        errors.append('prefix did not contain two solved and published startup poses')
    result = dict(passed=not errors, errors=errors, source_from_ns=clocks[0][0] if clocks else None,
                  source_cutoff_ns=end_ns, source_last_ns=clocks[-1][0] if clocks else None,
                  poses=n_poses, solves=len(solves), trace=rows,
                  scope='startup diagnosis only; no truth, actuation or control')
    (out / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
    if errors:
        out.rename(failed)
        print(f'{failed}: {errors}')
        return 1
    print(f'{out}: {len(solves)} solves and {n_poses} poses')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--binary', type=Path, default=NATIVE)
    parser.add_argument('--reference', type=Path, default=DEFAULT_COMMAND)
    parser.add_argument('--domain', type=int, choices=(222, 223), default=222)
    parser.add_argument('--seconds', type=float, default=3.2)
    parser.add_argument('--fixed-seed', action='store_true')
    parser.add_argument('--model-guard', action='store_true')
    args = parser.parse_args()
    if not 2.0 <= args.seconds <= 6.0:
        parser.error('prefix length must be between 2 and 6 s')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
