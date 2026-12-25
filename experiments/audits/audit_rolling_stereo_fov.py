"""Test stopped rolling-run blocker voxels against causal, recorded camera frusta."""

import argparse
from collections import Counter, defaultdict
from itertools import product
import json
from pathlib import Path

import numpy as np
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from tf2_msgs.msg import TFMessage

from audit_flat_avoidance import ns, seal
from online_bay_tracking import native_identity
from probe_live_bay_3d import MAP, PRIVATE_TF, same_alignment, stable_alignment
from project_guarded_native_b0 import open_bag_part


STATIC = '/stage3/live_tf_static'
INFO = tuple(f'/stage3/stereo/{side}/camera_info' for side in ('left', 'right'))
BODY = ('stage3_odom', 'stage3_base_link')
GAUGE = ('stage3_map', 'stage3_odom')
FLIP = np.array([1., -1., -1.])
EPS = 1e-9


def calibration(msg):
    k = np.asarray(msg.k).reshape(3, 3)
    if (msg.width <= 0 or msg.height <= 0 or not np.isfinite(k).all()
            or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(msg.d, 0.) or not np.allclose(np.asarray(msg.r).reshape(3, 3), np.eye(3))
            or not np.allclose(k, [[k[0, 0], 0., k[0, 2]], [0., k[1, 1], k[1, 2]], [0., 0., 1.]])):
        raise ValueError('expected the recorded rectified pinhole CameraInfo')
    return msg.header.frame_id, msg.width, msg.height, k[0, 0], k[1, 1], k[0, 2], k[1, 2]


def load(parts, until):
    types = {MAP: Octomap, PRIVATE_TF: TFMessage, STATIC: TFMessage, **dict.fromkeys(INFO, CameraInfo)}
    maps, pictures, transforms, extrinsics = defaultdict(set), defaultdict(dict), defaultdict(dict), {}
    terms = ','.join('?' for _ in types)
    for part in parts:
        with open_bag_part(part) as db:
            sql = ('SELECT t.name,m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
                   f'WHERE t.name IN ({terms}) ORDER BY m.id')
            for topic, raw in db.execute(sql, tuple(types)):
                msg = deserialize_message(raw, types[topic])
                if topic == MAP:
                    key = native_identity(msg)
                    if key and key[0] <= until:
                        maps[key[0]].add(key[1])
                elif topic in INFO:
                    tick = ns(msg.header.stamp)
                    if tick <= until:
                        cam = calibration(msg)
                        old = pictures[topic].setdefault(tick, cam)
                        if old != cam:
                            raise ValueError('conflicting same-stamp camera calibration')
                else:
                    for tf in msg.transforms:
                        pair = tf.header.frame_id, tf.child_frame_id
                        if pair not in (GAUGE, BODY) and not (topic == STATIC and pair[0] == BODY[1]):
                            continue
                        p, q = tf.transform.translation, tf.transform.rotation
                        pose = Rotation.from_quat((q.x, q.y, q.z, q.w)), np.array([p.x, p.y, p.z])
                        if topic == STATIC:
                            store, key = extrinsics, pair
                        else:
                            store, key = transforms[pair], ns(tf.header.stamp)
                        old = store.setdefault(key, pose)
                        if not same_alignment(old, pose):
                            raise ValueError('conflicting recorded transforms')
    return maps, pictures, transforms, extrinsics


def tests_for_eye(corners, extrinsic, body, gauge, camera):
    """Return definitely outside and wholly inside, leaving ambiguous boundaries."""
    _, width, height, fx, fy, cx, cy = camera
    r_eye, t_eye = extrinsic
    r_body, t_body = body
    r_map, t_map = gauge
    optical_in_map = r_map * r_body * r_eye
    origin = r_map.apply(r_body.apply(t_eye) + t_body) + t_map
    optical = optical_in_map.inv().apply((corners - origin).reshape(-1, 3)).reshape(corners.shape)
    x, y, z = np.moveaxis(optical, -1, 0)
    u, v = fx * x + cx * z, fy * y + cy * z
    halfspaces = np.stack((z, u + .5*z, (width-.5)*z - u, v + .5*z, (height-.5)*z - v), axis=-1)
    outside = np.any(np.all(halfspaces < -EPS, axis=1), axis=1)
    inside = np.all(halfspaces > EPS, axis=(1, 2))
    return outside, inside


def audit(run, blockers):
    if blockers['run'] != run.name:
        raise ValueError('blocker JSON belongs to a different recording')
    records = blockers['phases']['old_handoff']['records']
    row = next((r for r in records if 'first_straight_blockers' in r), None)
    if row is None:
        raise ValueError('expected exact logged handoff blocker coordinates')
    stamp = row['source_ns']
    detail = row['first_straight_blockers']
    columns = detail['new_unknown']['cells']
    cells = [(col['native_grid_index_ne'], vox) for col in columns for vox in col['raw_unknown_voxels']]
    if not cells:
        raise ValueError('no in-map raw unknown voxels to project')
    centers = np.asarray([vox['native_map_ned_m'] for _, vox in cells]) * FLIP
    corners = centers[:, None, :] + np.asarray(list(product((-.5, .5), repeat=3))) * detail['native_cell_step_m']
    _, parts = seal(run)
    maps, pictures, tf, lenses = load(parts, stamp)
    if maps.get(stamp) != {row['map_payload_sha256']}:
        raise ValueError('first blocker snapshot hash does not match the sealed native map')
    latest = stable_alignment(tf[GAUGE], stamp)
    if latest is None:
        raise ValueError('no stable map-frame bracket at the selected snapshot')

    potentially = np.zeros(len(cells), dtype=bool)
    wholly = np.zeros(len(cells), dtype=bool)
    frames, skipped = [], Counter()
    for tick in sorted(maps):
        if len(maps[tick]) != 1 or tick not in tf[BODY] or any(tick not in pictures[t] for t in INFO):
            skipped['missing_or_conflicting_exact_frame'] += 1
            continue
        gauge = stable_alignment(tf[GAUGE], tick)
        if gauge is None or not same_alignment(gauge[:2], latest[:2]):
            skipped['unbracketed_or_different_map_gauge'] += 1
            continue
        cameras = [pictures[t][tick] for t in INFO]
        keys = [(BODY[1], cam[0]) for cam in cameras]
        if len(set(keys)) != 2 or any(key not in lenses for key in keys):
            skipped['missing_calibrated_stereo_extrinsics'] += 1
            continue
        (outside_l, inside_l), (outside_r, inside_r) = [
            tests_for_eye(corners, lenses[key], tf[BODY][tick], gauge[:2], cam) for key, cam in zip(keys,cameras)]
        possible, full = ~(outside_l | outside_r), inside_l & inside_r
        potentially |= possible
        wholly |= full
        frames.append(dict(source_ns=tick, tf_bracket_ns=gauge[2], possibly_in_both=int(possible.sum()),
                           wholly_in_both=int(full.sum()), outside_at_least_one_eye=int((~possible).sum())))

    if not frames or frames[-1]['source_ns'] != stamp:
        raise ValueError('selected native map must have exact calibrated stereo/TF')
    results = [dict(native_index_ned=[*ij, vox['depth_index']], native_map_ned_m=vox['native_map_ned_m'],
                    visibility=('wholly_in_both_eyes' if full else 'boundary_possibly_in_both_eyes'
                                if possible else 'outside_stereo_in_all_eligible_frames'))
               for (ij, vox), possible, full in zip(cells, potentially, wholly)]
    return dict(run=run.name, blocker_map_source_ns=stamp, blocker_pose_source_ns=row['pose_source_ns'],
                blocker_map_sha256=row['map_payload_sha256'], voxel_edge_m=detail['native_cell_step_m'],
                new_unknown_columns=len(columns), columns_outside_native_xy=sum(c['native_grid_index_ne'] is None for c in columns),
                outside_native_voxel_addresses=sum(c['outside_native_slab_layers'] for c in columns),
                depth_only_outside_native_voxel_addresses=sum(c['outside_native_slab_layers'] for c in columns
                                                              if c['native_grid_index_ne'] is not None),
                eligible_frames=frames, skipped_native_frames=dict(skipped), raw_voxels=len(results),
                counts=dict(Counter(r['visibility'] for r in results)), voxels=results,
                scope='Exact native-map and paired CameraInfo/body-TF stamps through the blocked map, in a common stable gauge. '
                      'Eight corners of each recorded voxel are conservatively compared to each image frustum using intrinsic '
                      'calibration and both optical extrinsics. Boundary means possible, not proven stereo overlap. '
                      'Excludes non-native-map image stamps and non-voxel padding. No occlusion, disparity, ray validity, or control inference.')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    cli.add_argument('blockers', type=Path)
    cli.add_argument('--out', type=Path)
    args = cli.parse_args()
    report = audit(args.run, json.loads(args.blockers.read_text()))
    encoded = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if args.out:
        with args.out.open('x') as output:
            output.write(encoded)
    else:
        print(encoded, end='')


if __name__ == '__main__':
    main()
