"""Same-recording 3-D surface comparison. Read-only offline truth; no ROS graph."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET
import zlib

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String

from local_mapping_odom import FLIP, admitted_stamp, convert_odom, source_ns
from score_b0_clouds import bag_messages, truth_poses
from stereo_rig import read_stereo_rig


SUPPORT_M = .15  # Same shell support tolerance as the initial phase-3 B0 diagnostic.
PILLAR_ROI_MARGIN_M = .75  # Same horizontal margin as score_b0_clouds.py.
BOX_ROI_MARGIN_M = .35
PATCH_M = .20
PILLAR_STEP_DEG = 10
PILLAR_CORE_DEPTH_M = (1., 5.5)


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return Rotation.from_quat([q.x, q.y, q.z, q.w]), np.array([p.x, p.y, p.z])


def source_odometry(db):
    valid = {admitted_stamp(json.loads(deserialize_message(raw, String).data))
             for raw, in bag_messages(db, '/stage2/feedback/status')}
    result = {}
    for raw, in bag_messages(db, '/stage2/feedback/odometry'):
        msg = deserialize_message(raw, Odometry)
        stamp = source_ns(msg.header.stamp)
        if stamp in valid:
            result[stamp] = pose(convert_odom(msg))
    if not result:
        raise ValueError('no admitted Stage2 SVIn2 full-state odometry')
    return result


def truth_at(trajectory, tick):
    ticks, xyz, rot = trajectory
    idx = int(np.searchsorted(ticks, tick))
    if idx < len(ticks) and ticks[idx] == tick:
        return rot((tick-ticks[0])/1e9), xyz[idx]
    if idx in (0, len(ticks)) or ticks[idx]-ticks[idx-1] > 35_000_000:
        raise ValueError('offline truth is not bracketed at acquisition tick')
    frac = (tick-ticks[idx-1]) / (ticks[idx]-ticks[idx-1])
    return rot((tick-ticks[0])/1e9), xyz[idx-1] + frac * (xyz[idx]-xyz[idx-1])


def read_baseline(path, source, odometry):
    """Undo documented map-side correction at the final observed cloud tick."""
    meta = json.loads((path/'run_metadata.json').read_text())
    if Path(meta['input_run']).resolve() != source or meta['feedback_source'] != 'svin2':
        raise ValueError('baseline must use this same SVIn2 source recording')
    with np.load(path/'cloud_samples.npz') as bag:
        frame = bag['map_frames'][-1]
        if str(frame['frame']) != 'stage3_map':
            raise ValueError('baseline is not in the expected RTAB map frame')
        tick = int(frame['tick_ns'])
        xyz = bag['map_xyz'][bag['map_offset'][-2]:bag['map_offset'][-1]]
        if len(xyz) != int(frame['width']) * int(frame['height']):
            raise ValueError('expected full observed baseline cloud, not a subsample')
    with sqlite3.connect(f'{(path/"rtabmap.db").as_uri()}?mode=ro', uri=True) as db:
        nodes = [(i, raw) for i, timestamp, raw in db.execute('SELECT id,stamp,pose FROM Node')
                 if round(timestamp * 1e9) == tick]
        if len(nodes) != 1 or tick not in odometry:
            raise ValueError('no unique RTAB graph node and admitted odometry at final cloud tick')
        ident, raw = nodes[0]
        ids, poses = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        global_links = db.execute('SELECT COUNT(*) FROM Link WHERE type=1').fetchone()[0]
    ids = np.frombuffer(zlib.decompress(ids), dtype='<i4')
    poses = np.frombuffer(zlib.decompress(poses), dtype='<f4').reshape(len(ids), 3, 4)
    raw = np.frombuffer(raw, dtype='<f4').reshape(3, 4)
    (match,) = np.flatnonzero(ids == ident)
    final = poses[match]
    rotation, translation = odometry[tick]
    if not np.allclose(raw, np.column_stack((rotation.as_matrix(), translation)), atol=1e-5, rtol=0):
        raise ValueError('unoptimized graph pose does not match original admitted odometry')
    map_from_odom = Rotation.from_matrix(final[:, :3]) * rotation.inv()
    offset = final[:, 3] - map_from_odom.apply(translation)
    return map_from_odom.inv().apply(xyz-offset), dict(
        capture_tick_ns=tick, verified_final_graph_node_id=ident, global_closure_links_in_db=global_links,
        map_from_odom_translation_m=offset.tolist(), map_from_odom_rotation_deg=float(np.rad2deg(map_from_odom.magnitude())),
        baseline_frame_alignment='exact final optimized graph pose composed with inverse original admitted pose; no truth used')


def lens_projection(points, center, rotation, camera):
    xyz = rotation.inv().apply(points - center)
    fx, fy, cx, cy = camera.p[0], camera.p[5], camera.p[2], camera.p[6]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = fx * xyz[:, 0]/xyz[:, 2] + cx
        v = fy * xyz[:, 1]/xyz[:, 2] + cy
    return ((xyz[:, 2] >= .65) & (xyz[:, 2] <= 12.) &
            (u >= 4) & (u < camera.width-4) & (v >= 4) & (v < camera.height-4))


def camera_snapshots(db, robot, trajectory, odometry):
    mounts, _ = read_stereo_rig(robot)
    cameras = {}
    stereo_ticks = []
    for side in mounts:
        info = [deserialize_message(raw, CameraInfo) for raw, in bag_messages(db, f'/bluerov2/stereo/{side}/camera_info')]
        camera = info[0]
        calib = (camera.width, camera.height, tuple(camera.p))
        if any((m.width, m.height, tuple(m.p)) != calib for m in info):
            raise ValueError('camera projection changed in the source bag')
        cameras[side] = camera
        stereo_ticks.append({source_ns(m.header.stamp) for m in info})
    poses = []
    for tick in sorted(stereo_ticks[0] & stereo_ticks[1] & odometry.keys()):
        rotation, center = truth_at(trajectory, tick)
        poses.append(tuple((center+rotation.apply(mount.position), rotation*mount.rotation, cameras[side])
                           for side, mount in mounts.items()))
    return poses


def observable(patches, normals, snapshots):
    observed = np.zeros(len(patches), dtype=bool)
    for stereo in snapshots:
        pair = np.ones(len(patches), dtype=bool)
        for center, rot, camera in stereo:
            ray_to_lens = center - patches
            facing = np.einsum('ij,ij->i', normals, ray_to_lens) > 0.10*np.linalg.norm(ray_to_lens, axis=1)
            pair &= facing & lens_projection(patches, center, rot, camera)
        observed |= pair
    return observed


def surface_targets(scene):
    root = ET.parse(scene)
    result = {}
    for name in ('pillar_main', 'pillar_side', 'storage_crate'):
        obj = root.find(f'.//static[@name="{name}"]')
        wt, dims = obj.find('world_transform'), obj.find('dimensions')
        if np.linalg.norm(np.fromstring(wt.attrib['rpy'], sep=' ')) > 1e-7:
            raise ValueError('expected an axis-aligned B0 structure')
        center = np.fromstring(wt.attrib['xyz'], sep=' ')
        if obj.get('type') == 'cylinder':
            radius, height = float(dims.get('radius')), float(dims.get('height'))
            lo = max(center[2]-height/2, PILLAR_CORE_DEPTH_M[0])
            hi = min(center[2]+height/2, PILLAR_CORE_DEPTH_M[1])
            angle, depth = np.meshgrid(np.deg2rad(np.arange(-180, 180, PILLAR_STEP_DEG)+PILLAR_STEP_DEG/2),
                                       np.arange(lo+PATCH_M/2, hi, PATCH_M))
            xy = np.c_[np.cos(angle.ravel()), np.sin(angle.ravel())]
            patches = np.c_[center[:2]+radius*xy, depth.ravel()]
            normals = np.c_[xy, np.zeros(len(xy))]
            result[name] = (center, (radius, lo, hi), patches, normals, True)
        else:
            half = np.fromstring(dims.attrib['xyz'], sep=' ')/2
            patches, normals = [], []
            # Side faces only. Top/bottom are not evaluated for either structure class.
            for axis in (0, 1):
                lateral, height = np.meshgrid(np.arange(-half[1-axis]+PATCH_M/2, half[1-axis], PATCH_M),
                                              np.arange(-half[2]+PATCH_M/2, half[2], PATCH_M))
                for sign in (-1, 1):
                    side = np.zeros((lateral.size, 3))
                    side[:, axis], side[:, 1-axis], side[:, 2] = sign*half[axis], lateral.ravel(), height.ravel()
                    normal = np.zeros_like(side)
                    normal[:, axis] = sign
                    patches.append(side+center)
                    normals.append(normal)
            result[name] = (center, half, np.concatenate(patches), np.concatenate(normals), False)
    return result


def score(xyz, target, visible):
    center, dims, patches, _, cylinder = target
    if cylinder:
        radius, lo, hi = dims
        radial = np.linalg.norm(xyz[:, :2] - center[:2], axis=1)
        crop = (xyz[:, 2] >= lo) & (xyz[:, 2] <= hi) & (radial <= radius + PILLAR_ROI_MARGIN_M)
        residual = radial[crop] - radius
    else:
        local = xyz - center
        qp = np.abs(local[:, :2]) - dims[:2]
        crop = (np.abs(local[:, 2]) <= dims[2]) & (qp.max(axis=1) <= BOX_ROI_MARGIN_M)
        qp = qp[crop]
        residual = np.linalg.norm(np.maximum(qp, 0), axis=1) + np.minimum(np.max(qp, axis=1), 0)
    supported = np.abs(residual) <= SUPPORT_M
    surface = xyz[crop][supported]
    hits = cKDTree(surface).query(patches[visible], distance_upper_bound=SUPPORT_M)[0] if len(surface) else []
    covered = int(np.count_nonzero(np.isfinite(hits)))
    n_visible = int(visible.sum())
    return dict(roi_points=int(crop.sum()), support_points=len(surface), off_band_points=int(crop.sum())-len(surface),
                support_fraction=float(supported.mean()) if len(residual) else None,
                shell_bias_m=float(np.median(residual)) if len(residual) else None,
                shell_error_p95_m=float(np.percentile(np.abs(residual), 95)) if len(residual) else None,
                all_shell_patches=len(patches), potentially_visible_patches=n_visible,
                supported_visible_patches=covered, coverage_fraction=covered/n_visible if n_visible else None)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source', type=Path, help='original B0 recorded run')
    ap.add_argument('candidate', type=Path, nargs='?', help='local FLU xyz and anchor_tick_ns arrays')
    ap.add_argument('--baseline', type=Path, help='previous Stage3 run directory')
    ap.add_argument('--output', type=Path)
    args = ap.parse_args()
    if args.candidate is None and args.baseline is None:
        ap.error('provide a candidate NPZ, --baseline, or both')
    source = args.source.resolve()
    (db,) = (source/'raw').glob('*.db3')
    odometry = source_odometry(db)
    trajectory = truth_poses(db)
    maps = {}
    tick = min(odometry)
    if args.candidate is not None:
        with np.load(args.candidate) as candidate:
            if 'anchor_tick_ns' in candidate:
                tick = int(candidate['anchor_tick_ns'].item())
            maps['candidate'] = (candidate['xyz'], {})
    if args.baseline is not None:
        maps['baseline'] = read_baseline(args.baseline.resolve(), source, odometry)
    if tick not in odometry:
        raise ValueError('anchor_tick_ns must be an exact admitted odometry tick')
    ref_rotation, ref_center = truth_at(trajectory, tick)
    local_rotation, local_center = odometry[tick]
    world_from_local = ref_rotation * FLIP.inv() * local_rotation.inv()
    scene = source/'config_snapshot'
    snapshots = camera_snapshots(db, scene/'robot.scn', trajectory, odometry)
    targets = surface_targets(scene/'world.scn')
    visible = {name: observable(surface[2], surface[3], snapshots) for name, surface in targets.items()}
    result = dict(source=source.name, gauge_anchor_admitted_tick_ns=tick, stereo_pose_pairs=len(snapshots),
                  truth_use='offline one-pose gauge registration and visibility/structure scoring only; no fit, ICP, or truth inputs to maps',
                  support_tolerance_m=SUPPORT_M, pillar_roi_outer_margin_m=PILLAR_ROI_MARGIN_M,
                  box_roi_outer_margin_m=BOX_ROI_MARGIN_M,
                  coverage_definition='patch centres with a support-band point within 0.15 m, divided by potentially visible patch centres. Potential visibility requires both source cameras in bounds, 0.65–12 m depth and front-facing angle at any admitted stereo tick; unknown occlusions and texture are not modeled.',
                  contamination_definition='off-band points within fixed structure ROI; some may be genuine adjacent structures, not a map-wide false-positive rate.',
                  maps={})
    for name, (xyz, meta) in maps.items():
        if xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
            raise ValueError(f'{name} xyz must be finite Nx3')
        xyz = world_from_local.apply(xyz-local_center) + ref_center
        result['maps'][name] = dict(total_points=len(xyz), **meta,
                                   targets={target: score(xyz, spec, visible[target]) for target, spec in targets.items()})
    payload = json.dumps(result, indent=2, allow_nan=False)+'\n'
    if args.output:
        with args.output.open('x') as out:
            out.write(payload)
    print(payload, end='')


if __name__ == '__main__':
    main()
