#!/usr/bin/env python3
"""Add multi-frame Omniscan 3D side-scan endpoints to a planning volume.

The simulated Omniscan 3D is two vertical side-scan fans (port/starboard)
sharing an underside-centre mount, yawed 45 deg forward-outward and tilted
12 deg down.  Each strong beam peak is projected
into local_ned using admitted odometry and the live stage3_map correction.
Only cells supported by at least --min-votes independent frames are marked
occupied; free and unknown cells are never expanded by this script.
"""

import argparse
import json
import sys
from collections import OrderedDict
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'stage4'))

import sonar_hardware
from fuse_fls_free_space import (
    FLIP_NED, STAGE3_MAP, TF_PAIR, bag_database, lookup_transform, pose_at,
    pose_values, read_rows,
)
from live_opti_acoustic_cloud import fan_directions, fls_peaks, source_ns
from local_mapping_odom import BODY, ODOM
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


def extract_image(msg, spec, directions, min_peak):
    points, strength = fls_peaks(msg, spec, directions)
    keep = strength >= min_peak
    return points[keep], strength[keep]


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
    ap.add_argument('--volume', type=Path, required=True, help='input planning_volume.npz')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--min-votes', type=int, default=2)
    ap.add_argument('--min-peak', type=int, default=18)
    ap.add_argument('--max-range', type=float, default=12.0,
                    help='ignore Omniscan endpoints farther than this slant range (m)')
    ap.add_argument('--clearance', type=float, default=.55)
    ap.add_argument('--min-depth', type=float, default=1.5)
    ap.add_argument('--max-depth', type=float, default=3.5)
    args = ap.parse_args()
    if args.min_votes < 1 or args.max_range <= 0:
        raise ValueError('invalid vote or range threshold')

    layout = sonar_hardware.read_layout(args.scene)
    if layout.profile != 'echo_omniscan3d' or not layout.omniscan:
        raise ValueError('scene has no simulated Omniscan 3D side-scan sensors')
    specs = {spec.topic: spec for spec in layout.omniscan}
    directions = {spec.topic: fan_directions(spec.beams, spec.horizontal_fov)
                  for spec in layout.omniscan}
    mounts = {spec.topic: sonar_hardware.mount(spec) for spec in layout.omniscan}

    volume = Volume.read(args.volume)
    database = bag_database(args.bag)
    topics = (*specs, '/stage3/provisional/odometry', '/stage3/live_tf')
    rows = read_rows(database, topics)
    messages = []
    poses = OrderedDict()
    tf_times, tf_poses = [], []
    last_pose_tick = 0
    for topic, bag_stamp, data in rows:
        bag_stamp = int(bag_stamp)
        if topic in specs:
            messages.append((bag_stamp, topic, deserialize_message(data, Image)))
        elif topic == '/stage3/provisional/odometry':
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

    if not messages:
        raise ValueError('no Omniscan 3D images in bag')
    if not poses:
        raise ValueError('no admitted odometry in bag')

    votes = np.zeros(volume.voxels.shape, dtype=np.uint16)
    votes_flat = votes.ravel()
    counts = dict(images=len(messages), with_pose=0, with_return=0, rejected=0,
                  endpoints=0, inside_range=0, inside_volume=0, voxels_with_vote=0)
    shape = np.asarray(volume.voxels.shape)
    for bag_stamp, topic, msg in messages:
        spec = specs[topic]
        try:
            tick = source_ns(msg.header.stamp)
            points, _ = extract_image(msg, spec, directions[topic], args.min_peak)
        except ValueError:
            counts['rejected'] += 1
            continue
        pose = pose_at(poses, tick)
        if pose is None:
            continue
        counts['with_pose'] += 1
        p_odom, r_odom, _ = pose
        t_mo, r_mo, _ = lookup_transform(tf_times, tf_poses, bag_stamp)
        p_map = t_mo + r_mo.apply(p_odom)
        r_map = r_mo * r_odom
        if not len(points):
            continue
        counts['with_return'] += 1
        ranges = np.linalg.norm(points, axis=1)
        keep = (ranges >= spec.range_min) & (ranges <= args.max_range)
        counts['endpoints'] += int(keep.sum())
        if not keep.any():
            continue
        counts['inside_range'] += int(keep.sum())
        mount_p, mount_r = mounts[topic]
        point_map = p_map + r_map.apply(mount_p + mount_r.apply(points[keep]))
        point_ned = point_map * FLIP_NED
        cells = np.floor((point_ned - volume.origin) / volume.step).astype(np.int64)
        inside = ((cells >= 0) & (cells < shape)).all(axis=1)
        counts['inside_volume'] += int(inside.sum())
        if not inside.any():
            continue
        cells = cells[inside]
        unique = np.unique((cells[:, 0] * shape[1] + cells[:, 1]) * shape[2] + cells[:, 2])
        np.add.at(votes_flat, unique, 1)

    occupied_votes = votes >= args.min_votes
    counts['voxels_with_vote'] = int((votes > 0).sum())
    counts['voxels_confirmed'] = int(occupied_votes.sum())
    before = volume.voxels.copy()
    added_from_unknown = int(((before == UNKNOWN) & occupied_votes).sum())
    added_from_free = int(((before == FREE) & occupied_votes).sum())
    already_occupied = int(((before == OCCUPIED) & occupied_votes).sum())
    merged = volume.voxels.copy()
    merged[occupied_votes] = OCCUPIED
    out_volume = Volume(merged, volume.origin, volume.step, 'local_ned')

    args.out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out / 'omniscan3d_votes.npz', votes=votes,
                        origin_ned_m=volume.origin, resolution_m=volume.step,
                        frame='local_ned', min_votes=args.min_votes,
                        max_range_m=args.max_range)
    out_volume.write(args.out / 'planning_volume.npz',
                     f'input planning volume plus multi-frame Omniscan3D occupied votes>={args.min_votes}')
    summary = dict(
        scope='offline Omniscan 3D side-scan endpoint insertion into planning volume occupied layer',
        bag=str(args.bag), scene=str(args.scene), volume=str(args.volume),
        sonar_profile=layout.profile,
        sonar=[spec.as_dict() for spec in layout.omniscan],
        min_votes=args.min_votes, min_peak=args.min_peak, max_range_m=args.max_range,
        clearance_m=args.clearance, min_depth_m=args.min_depth, max_depth_m=args.max_depth,
        counts=counts,
        occupied_added_from_unknown=added_from_unknown,
        occupied_added_from_free=added_from_free,
        occupied_already=already_occupied,
        before=evaluate(volume, args.clearance, args.min_depth, args.max_depth),
        after=evaluate(out_volume, args.clearance, args.min_depth, args.max_depth),
        output_volume=str(args.out / 'planning_volume.npz'))
    (args.out / 'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
