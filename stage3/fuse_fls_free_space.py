#!/usr/bin/env python3
"""Carve conservative FLS free-space rays into the native RTAB 3D planning volume."""

import argparse
from bisect import bisect_right
from collections import OrderedDict
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import label
from scipy.spatial.transform import Rotation

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'stage4'))

import sonar_hardware
from fls_free import MARGIN_M, SUSPECT, free_ranges
from live_opti_acoustic_cloud import fan_directions, pose_at, pose_values, source_ns
from local_mapping_odom import BODY, ODOM
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


STAGE3_MAP = 'stage3_map'
TF_PAIR = (STAGE3_MAP, ODOM)
FLIP_NED = np.array((1., -1., -1.))


def bag_database(path):
    path = Path(path)
    if path.is_dir():
        databases = sorted(path.glob('*.db3'))
        if len(databases) != 1:
            raise ValueError(f'expected exactly one .db3 bag in {path}')
        return databases[0]
    if not path.is_file():
        raise ValueError(f'missing bag database {path}')
    return path


def read_rows(database, topics):
    con = sqlite3.connect(f'file:{database}?mode=ro', uri=True)
    try:
        marks = ','.join('?' for _ in topics)
        return con.execute(
            f'SELECT t.name, m.timestamp, m.data FROM messages m '
            f'JOIN topics t ON m.topic_id = t.id '
            f'WHERE t.name IN ({marks}) ORDER BY m.timestamp ASC',
            tuple(topics)).fetchall()
    finally:
        con.close()


def extract_fls_image(msg, spec):
    tick = source_ns(msg.header.stamp)
    if (msg.header.frame_id != spec.frame or tick <= 0
            or msg.encoding not in ('mono8', '8UC1')
            or (msg.width, msg.height) != (spec.beams, spec.bins)
            or msg.step < spec.beams or len(msg.data) != spec.bins * msg.step):
        raise ValueError('invalid original-stamp FLS header or layout')
    return tick, np.frombuffer(msg.data, dtype=np.uint8).reshape(spec.bins, msg.step)[:, :spec.beams]


def no_return_limits(image, max_range, spec):
    # Beams with no echo above the suspect threshold are treated as free only
    # up to a conservative short range. This keeps unknown water beyond that
    # range, while close-range no-return rays can still fill the traversed tube.
    near_first = image[::-1]
    no_echo = (near_first < SUSPECT).all(axis=0)
    limits = np.zeros(spec.beams, dtype=float)
    limit = max_range - MARGIN_M
    if limit > spec.range_min:
        limits[1:-1] = np.where(no_echo[1:-1], limit, 0.)
    return limits


def lookup_transform(times, transforms, stamp):
    i = bisect_right(times, stamp) - 1
    if i < 0:
        return np.zeros(3), Rotation.identity(), False
    translation, rotation = transforms[i]
    return translation, rotation, True


def carve_frame(origin_ned, directions_ned, limits, volume, sample_step, free_votes_flat, min_range):
    if not len(limits):
        return 0, 0
    max_s = int(np.ceil((float(limits.max()) - min_range) / sample_step))
    if max_s <= 0:
        return 0, 0
    s = min_range + np.arange(max_s, dtype=float) * sample_step
    points = origin_ned[None, None, :] + directions_ned[:, None, :] * s[None, :, None]
    cells = np.floor((points - volume.origin) / volume.step).astype(np.int64)
    valid = s[None, :] < limits[:, None]
    shape = np.asarray(volume.voxels.shape)
    inside = valid & ((cells >= 0) & (cells < shape)).all(axis=2)
    clipped = np.clip(cells, 0, shape - 1)
    flat = ((clipped[..., 0] * shape[1] + clipped[..., 1]) * shape[2] + clipped[..., 2])
    occupied = (volume.voxels == OCCUPIED).ravel()
    blocked = occupied[flat] & inside
    has_block = blocked.any(axis=1)
    first_block = np.where(has_block, blocked.argmax(axis=1), max_s)
    keep = inside & (np.arange(max_s)[None, :] < first_block[:, None])
    keys = flat[keep]
    if not len(keys):
        return int(valid.sum()), 0
    unique = np.unique(keys)
    np.add.at(free_votes_flat, unique, 1)
    return int(valid.sum()), int(len(unique))


def union_metrics(safe, volume, min_depth, max_depth):
    lo = max(0, int(round((min_depth - volume.origin[2]) / volume.step)))
    hi = min(volume.voxels.shape[2], int(round((max_depth - volume.origin[2]) / volume.step)))
    mask = safe[:, :, lo:hi].any(axis=2)
    labels, count = label(mask, structure=np.ones((3, 3), dtype=int))
    sizes = sorted((int(v) for v in np.bincount(labels.ravel())[1:]), reverse=True)
    return dict(union_cells=int(mask.sum()), components=int(count),
                largest_component=sizes[0] if sizes else 0)


def evaluate(volume, clearance, min_depth, max_depth):
    cert = CertifiedSpace(volume, clearance)
    result = dict(certified_voxels=int(cert.safe.sum()),
                  free=int((volume.voxels == FREE).sum()),
                  occupied=int((volume.voxels == OCCUPIED).sum()),
                  unknown=int((volume.voxels == UNKNOWN).sum()))
    result.update(union_metrics(cert.safe, volume, min_depth, max_depth))
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bag', type=Path, required=True, help='raw bag directory or .db3 database')
    ap.add_argument('--scene', type=Path, required=True, help='config_snapshot/robot.scn')
    ap.add_argument('--volume', type=Path, required=True, help='RTAB planning_volume.npz')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--clearance', type=float, default=.55)
    ap.add_argument('--min-depth', type=float, default=1.5)
    ap.add_argument('--max-depth', type=float, default=3.5)
    ap.add_argument('--sample-step', type=float, default=None,
                    help='ray sampling step; default is one third of the volume voxel')
    ap.add_argument('--no-return-range', type=float, default=0.,
                    help='optional short range (m) for beams with no echo above SUSPECT; 0 disables')
    ap.add_argument('--min-votes', type=int, default=2,
                    help='minimum independent FLS frames needed to turn unknown into free')
    ap.add_argument('--thresholds', type=int, nargs='+', default=(1, 2, 3, 4, 6),
                    help='vote thresholds to report in the ablation')
    args = ap.parse_args()

    volume = Volume.read(args.volume)
    if args.sample_step is None:
        sample_step = volume.step / 3.
    else:
        sample_step = args.sample_step
    if sample_step <= 0:
        raise ValueError('sample step must be positive')

    layout = sonar_hardware.read_layout(args.scene)
    spec = layout.fls
    sonar_p, sonar_r = sonar_hardware.mount(spec)
    directions = fan_directions(spec.beams, spec.horizontal_fov)
    database = bag_database(args.bag)
    topics = (spec.topic,
              '/stage3/provisional/odometry', '/stage3/live_tf')
    rows = read_rows(database, topics)

    poses = OrderedDict()
    fls = []
    tf_times, tf_poses = [], []
    last_pose_tick = 0
    for topic, bag_stamp, data in rows:
        bag_stamp = int(bag_stamp)
        if topic == topics[0]:
            fls.append((bag_stamp, deserialize_message(data, Image)))
        elif topic == topics[1]:
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if ((msg.header.frame_id, msg.child_frame_id) != (ODOM, BODY)
                    or tick <= last_pose_tick):
                continue
            try:
                poses[tick] = pose_values(msg.pose.pose.position, msg.pose.pose.orientation)
            except ValueError:
                continue
            last_pose_tick = tick
        else:
            msg = deserialize_message(data, TFMessage)
            for transform in msg.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == TF_PAIR:
                    t, r = pose_values(transform.transform.translation,
                                       transform.transform.rotation)
                    tf_times.append(bag_stamp)
                    tf_poses.append((t, r))

    if not fls:
        raise ValueError('no FLS images in bag')
    if not poses:
        raise ValueError('no admitted odometry in bag')

    free_votes = np.zeros(volume.voxels.shape, dtype=np.uint16)
    free_votes_flat = free_votes.ravel()
    counts = dict(fls_frames=len(fls), fls_with_pose=0, fls_with_free=0,
                  early_map_identity=0, free_rays=0, no_return_rays=0, ray_samples=0,
                  free_voxels_visited=0)
    for bag_stamp, msg in fls:
        try:
            tick, image = extract_fls_image(msg, spec)
        except ValueError:
            count = counts.get('fls_rejected', 0) + 1
            counts['fls_rejected'] = count
            continue
        pose = pose_at(poses, tick)
        if pose is None:
            continue
        counts['fls_with_pose'] += 1
        p_odom, r_odom, _ = pose
        t_mo, r_mo, found = lookup_transform(tf_times, tf_poses, bag_stamp)
        if not found:
            counts['early_map_identity'] += 1
        p_map = t_mo + r_mo.apply(p_odom)
        r_map = r_mo * r_odom
        origin_map = p_map + r_map.apply(sonar_p)
        directions_map = r_map.apply(sonar_r.apply(directions))
        origin_ned = origin_map * FLIP_NED
        directions_ned = directions_map * FLIP_NED
        limits = free_ranges(image, shape=(spec.bins, spec.beams),
                             min_range=spec.range_min, max_range=spec.range_max,
                             neighbor_bins=spec.neighbor_bins)
        if args.no_return_range > 0:
            no_ret = no_return_limits(image, args.no_return_range, spec)
            counts['no_return_rays'] += int((no_ret > limits).sum())
            limits = np.maximum(limits, no_ret)
        keep = limits > spec.range_min
        if not keep.any():
            continue
        counts['fls_with_free'] += 1
        counts['free_rays'] += int(keep.sum())
        valid, visited = carve_frame(origin_ned, directions_ned[keep], limits[keep],
                                     volume, sample_step, free_votes_flat, spec.range_min)
        counts['ray_samples'] += valid
        counts['free_voxels_visited'] += visited

    base_metrics = evaluate(volume, args.clearance, args.min_depth, args.max_depth)
    ablation = {}
    for threshold in sorted(set(args.thresholds) | {args.min_votes}):
        merged = volume.voxels.copy()
        fill = (merged == UNKNOWN) & (free_votes >= threshold)
        merged[fill] = FREE
        candidate = Volume(merged, volume.origin, volume.step, 'local_ned')
        metrics = evaluate(candidate, args.clearance, args.min_depth, args.max_depth)
        metrics['unknown_to_free'] = int(fill.sum())
        ablation[str(threshold)] = metrics

    chosen = volume.voxels.copy()
    fill = (chosen == UNKNOWN) & (free_votes >= args.min_votes)
    chosen[fill] = FREE
    merged_volume = Volume(chosen, volume.origin, volume.step, 'local_ned')
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out / 'fls_free_votes.npz', free_votes=free_votes,
                        origin_ned_m=volume.origin, resolution_m=volume.step,
                        frame='local_ned', source='conservative FLS free ranges')
    merged_volume.write(args.out / 'planning_volume.npz',
                        f'RTAB native observed leaves plus FLS free rays (votes>={args.min_votes})')
    summary = dict(scope='offline FLS free-space carving into native RTAB 3D volume',
                   bag=str(args.bag), scene=str(args.scene), volume=str(args.volume),
                   graph_mode='latest stage3_map->stage3_odom at or before each FLS bag time; identity before first',
                   sample_step_m=sample_step, no_return_range_m=args.no_return_range,
                   clearance_m=args.clearance,
                   min_depth_m=args.min_depth, max_depth_m=args.max_depth,
                   min_votes=args.min_votes, sonar_profile=layout.profile,
                   sonar=spec.as_dict(), counts=counts, base=base_metrics,
                   ablation=ablation, chosen=ablation[str(args.min_votes)],
                   output_volume=str(args.out / 'planning_volume.npz'))
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
