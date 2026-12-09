#!/usr/bin/env python3
"""Adapt audited SVIn2 VIO pose snapshots to source-stamped shadow observations."""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


POSE_COLUMNS = ('stamp_ns', 'frame_id', 'child_frame_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')
CHANNEL = '/stage2_vio/okvis_odometry'
NODE = [['/stage2_vio', 'okvis_node']]
UNKNOWN_ENDPOINT = ['_NODE_NAMESPACE_UNKNOWN_', '_NODE_NAME_UNKNOWN_']
STEREO_IMU = {f'/bluerov2/stereo/{eye}/image_color' for eye in ('left', 'right')} | {'/bluerov2/imu'}
ALLOWED_INPUTS = STEREO_IMU | {f'/bluerov2/stereo/{eye}/camera_info' for eye in ('left', 'right')} | {
    '/clock', '/bluerov2/pressure', '/bluerov2/msis/last_beam'}
WORLD_DOWN = np.array([0., 0., -1.])


def parse_poses(raw):
    """Decode the audit CSV, without silently sorting, filling, or changing its gauges."""
    rows = csv.DictReader(io.StringIO(raw.decode('utf-8'), newline=''))
    if tuple(rows.fieldnames or ()) != POSE_COLUMNS:
        raise ValueError('expected the original optimized-pose audit CSV schema')
    previous = 0
    output = []
    for row in rows:
        if None in row or any(value is None for value in row.values()):
            raise ValueError('malformed optimized-pose CSV row')
        stamp = int(row['stamp_ns'])
        if stamp <= previous:
            raise ValueError('source pose stamps must be positive and strictly increasing')
        previous = stamp
        # In this audited Publisher.cpp branch child_frame_id names the twist frame,
        # not the tracked body to which the pose refers. The pose convention is verified via configuration.
        if (row['frame_id'], row['child_frame_id']) != ('world', 'world'):
            raise ValueError('unrecognized world/twist frame in optimized VIO output')
        numbers = [float(row[k]) for k in POSE_COLUMNS[3:]]
        if not all(math.isfinite(v) for v in numbers):
            raise ValueError('nonfinite position or rotation in optimized VIO output')
        quaternion = np.array(numbers[3:])
        norm = np.linalg.norm(quaternion)
        if not math.isclose(norm, 1., abs_tol=1e-6, rel_tol=0.):
            raise ValueError('pose quaternion is not normalized within tolerance')
        output.append(dict(stamp_ns=stamp, available_ns=None, position_world_m=numbers[:3],
                           q_world_from_body_xyzw=(quaternion/norm).tolist()))
    return output


def validate_replay(summary, command):
    publishers = list(summary.get('publisher_endpoints', {}).values())
    known_publishers = [[name for name in names if name != UNKNOWN_ENDPOINT] for names in publishers]
    inputs = summary.get('input_endpoints', {})
    if (summary.get('passed') is not True or summary.get('truth_and_control_excluded') is not True or
            summary.get('issues') != [] or summary.get('scope') != 'optimized VIO output only' or
            summary.get('expected_uninitialized') is True or summary.get('clock_samples', 0) < 1 or
            summary.get('player_exit') != 0 or summary.get('estimator_exit_after_cleanup') != 0 or
            known_publishers != [NODE] or any(not any(NODE[0] in endpoint_names for endpoint_names in
                    inputs.get(topic, {}).values()) for topic in STEREO_IMU)):
        raise ValueError('expected a passed, unassisted VIO replay with one isolated SVIn2 publisher')
    args, play = command['estimator'], command['player']
    if (args[:4] != ['ros2', 'run', 'okvis_ros', 'okvis_node'] or '__ns:=/stage2_vio' not in args or
            'use_sim_time:=true' not in args or play[:3] != ['ros2', 'bag', 'play'] or
            play.count('--topics') != 1 or '--clock' in play):
        raise ValueError('unexpected replay command or time policy')
    topics = set(play[play.index('--topics') + 1:])
    if not (STEREO_IMU | {'/clock'}) <= topics <= ALLOWED_INPUTS:
        raise ValueError('replay topics are not the sensor-only allowlist')
    configs = [item.split(':=', 1)[1] for item in args if item.startswith('config_filename:=')]
    if len(configs) != 1:
        raise ValueError('expected one actually used SVIn2 configuration')
    return Path(configs[0])


def validate_config(raw):
    text = raw.decode('utf-8')
    first, _, body = text.partition('\n')
    conf = yaml.safe_load(body if first == '%YAML:1.0' else text)
    publishing = conf['publishing_options']
    # The pinned Publisher branches for B and Wc define T_Wc_B and the world twist frame.
    identity = np.eye(4).ravel()
    if (publishing.get('trackedBodyFrame') != 'B' or publishing.get('velocitiesFrame') != 'Wc' or
            publishing.get('publishImuPropagatedState') is not False or
            not np.array_equal(publishing.get('T_Wc_W'), identity) or
            not np.array_equal(conf['imu_params'].get('T_BS'), identity) or
            any(conf.get(key) is not False for key in ('isSonarUsed', 'isDepthUsed', 'isRelocalization'))):
        raise ValueError('unsupported pose-frame or non-VIO configuration; do not infer an alternate transform')


def heading(orientation):
    forward = orientation.apply([1., 0., 0.])
    forward -= WORLD_DOWN * float(np.dot(forward, WORLD_DOWN))
    norm = np.linalg.norm(forward)
    if norm < 1e-6:
        raise ValueError('undefined sea-level heading because body forward is vertical')
    return forward / norm


def relative_edge(reference, moving):
    """Convert spatial axes without registering the arbitrary VIO world to global NED."""
    a, b = (row['stamp_ns'] for row in (reference, moving))
    if not 0 < a < b:
        raise ValueError('expected ordered, distinct state anchors')
    qa, qb = (Rotation.from_quat(row['q_world_from_body_xyzw']) for row in (reference, moving))
    forward_a, forward_b = heading(qa), heading(qb)
    right_a = np.cross(WORLD_DOWN, forward_a)
    offset = np.asarray(moving['position_world_m']) - np.asarray(reference['position_world_m'])
    return dict(reference_ns=a, moving_ns=b, available_ns=None,
                delta_xy_m=[float(forward_a @ offset), float(right_a @ offset)],
                delta_depth_m=float(WORLD_DOWN @ offset),
                delta_yaw_rad=math.atan2(right_a @ forward_b, forward_a @ forward_b))


def mask_poses(poses, windows):
    """Fault inject half-open time windows without spanning the removed segments."""
    windows = sorted(tuple(pair) for pair in windows)
    if any(not 0 < a < b for a, b in windows) or any(old[1] > new[0] for old, new in zip(windows, windows[1:])):
        raise ValueError('fault windows must be ordered, positive, and non-overlapping')
    visible, edges = [], []
    for row in poses:
        tick = row['stamp_ns']
        if any(a <= tick < b for a, b in windows):
            continue
        segment = sum(b <= tick for _, b in windows)
        observation = dict(row, segment_id=segment)
        if visible and visible[-1]['segment_id'] == segment:
            edges.append(dict(relative_edge(visible[-1], observation), segment_id=segment))
        visible.append(observation)
    return visible, edges, windows


def adapt(trial, masks=()):
    evidence = {key: (trial/name).read_bytes() for key, name in {'report': 'summary.json',
                'command': 'command.json', 'poses': 'poses.csv'}.items()}
    summary, command = (json.loads(evidence[key]) for key in ('report', 'command'))
    evidence['config'] = validate_replay(summary, command).read_bytes()
    validate_config(evidence['config'])
    rows = parse_poses(evidence['poses'])
    if len(rows) != summary.get('optimized_poses') or len(rows) < 3:
        raise ValueError('optimized pose count disagrees with the passed replay audit')
    visible, edges, windows = mask_poses(rows, masks)
    return dict(scope='audited SVIn2 VIO-only posterior, isolated source-time shadow input', channel=CHANNEL,
                world_frame='local SVIn2 gravity-aligned +Z-up world, arbitrary yaw and origin',
                pose_convention='T_world_from_body, FRD body; CSV child world describes twist only',
                relative_axes='reference leveled body; +x forward, +y right, +z down; yaw positive clockwise',
                availability_status='unknown: observer saved source header stamps only, no arrival stamp or DDS latency',
                release_to_estimator_or_control=False, total_optimized_poses=len(rows),
                excluded_pose_count=len(rows)-len(visible), fault_windows_ns=windows,
                input_sha256={key: hashlib.sha256(raw).hexdigest() for key, raw in evidence.items()},
                observations=visible, relative_edges=edges)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path, help='directory of an audited VIO-only smoke replay')
    parser.add_argument('output', type=Path)
    parser.add_argument('--mask-ns', type=int, nargs=2, action='append', default=[], metavar=('START', 'END'))
    args = parser.parse_args()
    result = adapt(args.trial, args.mask_ns)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
