"""Audit where real B0 stereo pairs looked and what the candidate reconstructed."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path
import sqlite3
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from sensor_msgs.msg import CameraInfo

from local_mapping_odom import FLIP, source_ns
from score_surface_reconstruction import (
    PILLAR_ROI_MARGIN_M, SUPPORT_M, bag_messages, observable, source_odometry,
    surface_targets, truth_at, truth_poses,
)
from stereo_rig import read_stereo_rig


SECTORS = ('front_south', 'side_east', 'rear_north', 'side_west')
LABELS = ('正面（南）', '东侧', '背面（北）', '西侧')
SENSOR = '/bluerov2/stereo'


def sectors(ne):
    """Centered +/-45 deg cardinal sectors in the run's world NED frame."""
    n, e = np.asarray(ne).T
    return np.floor((np.arctan2(e, n) + np.pi/4) / (np.pi/2)).astype(int) % 4


def image_ticks(db_path, side):
    sql = ('SELECT substr(data, 1, 12) FROM messages '
           'WHERE topic_id=(SELECT id FROM topics WHERE name=? AND type=?)')
    with sqlite3.connect(f'{db_path.as_uri()}?mode=ro', uri=True) as db:
        ticks = set()
        for (prefix,) in db.execute(sql, (f'{SENSOR}/{side}/image_color', 'sensor_msgs/msg/Image')):
            endian = {b'\0\0': '>', b'\0\1': '<'}.get(prefix[:2])
            if endian is None or len(prefix) != 12:
                raise ValueError('unsupported image CDR header')
            sec, ns = struct.unpack_from(endian + 'iI', prefix, 4)
            if sec < 0 or ns >= 1_000_000_000:
                raise ValueError('invalid image source timestamp')
            ticks.add(sec * 1_000_000_000 + ns)
    return ticks


def read_snapshots(db, robot, trajectory, odometry):
    mounts, _ = read_stereo_rig(robot)
    stats, calibrations = {}, {}
    valid = set(odometry)
    for side in mounts:
        extrinsic_topic = f'{SENSOR}/{side}/camera_info'
        messages = (deserialize_message(raw, CameraInfo) for raw, in bag_messages(db, extrinsic_topic))
        infos = {source_ns(info.header.stamp): info for info in messages}
        if not infos:
            raise ValueError(f'missing {extrinsic_topic}')
        sample = next(iter(infos.values()))
        shape = sample.width, sample.height
        if any((i.width, i.height, tuple(i.p), i.header.frame_id) !=
               (*shape, tuple(sample.p), f'bluerov2/camera_{side}') for i in infos.values()):
            raise ValueError('unexpected calibration change or camera frame')
        ticks = image_ticks(db, side)
        valid &= ticks & infos.keys()
        calibrations[side] = sample
        stats[side] = dict(image_ticks=len(ticks), camera_info_ticks=len(infos), raster=shape)
    snapshots, used = [], []
    for tick in sorted(valid):
        try:
            body_rot, body_xyz = truth_at(trajectory, tick)
        except ValueError:  # Cannot score physical pose across a truth-data gap.
            continue
        snapshots.append(tuple((body_xyz + body_rot.apply(mount.position),
                                body_rot * mount.rotation, calibrations[side])
                               for side, mount in mounts.items()))
        used.append(tick)
    if not snapshots:
        raise ValueError('no exact stereo pairs with admitted odometry and bounded truth interpolation')
    return snapshots, used, stats, len(valid)


def axis_hits(center, optical_axis, target):
    """Check central ray against the finite scored side shell, not its end caps."""
    origin, (radius, lo, hi), *_ = target
    p = center[:2] - origin[:2]
    v = optical_axis[:2]
    a, b = v @ v, p @ v
    disc = b*b - a*(p @ p - radius*radius)
    if a <= 1e-12 or disc < 0:
        return False
    t = (-b - np.sqrt(disc)) / a
    return bool(.65 <= t <= 12. and lo <= center[2] + t*optical_axis[2] <= hi)


def evaluate(xyz, target, snapshots):
    center, (radius, lo, hi), patches, normals, _ = target
    radial_error = np.abs(np.linalg.norm(xyz[:, :2] - center[:2], axis=1) - radius)
    depth = (lo <= xyz[:, 2]) & (xyz[:, 2] <= hi)
    shell = xyz[depth & (radial_error <= SUPPORT_M)]
    roi = xyz[depth & (np.linalg.norm(xyz[:, :2] - center[:2], axis=1) <= radius + PILLAR_ROI_MARGIN_M)]
    visible = observable(patches, normals, snapshots)
    hit = np.zeros(len(patches), bool)
    if len(shell):
        hit = cKDTree(shell).query(patches, distance_upper_bound=SUPPORT_M)[0] < np.inf
    camera_xy, directions, aimed = [], [], []
    for stereo in snapshots:
        position = [eye[0] for eye in stereo]
        forward = [eye[1].apply((0., 0., 1.)) for eye in stereo]
        camera_xy.append(np.mean(position, axis=0)[:2])
        directions.append(np.mean(forward, axis=0)[:2])
        aimed.append(all(axis_hits(p, v, target) for p, v in zip(position, forward)))
    camera_xy, directions, aimed = np.array(camera_xy), np.array(directions), np.array(aimed)
    patch_sector = sectors(normals[:, :2])
    cam_sector = sectors(camera_xy - center[:2])
    scores = {}
    for name, s in zip(SECTORS, (2, 1, 0, 3)):
        sector = patch_sector == s
        scores[name] = dict(
            camera_pairs=int(np.count_nonzero(cam_sector == s)),
            both_optical_axes_hit=int(np.count_nonzero((cam_sector == s) & aimed)),
            reference_patches=int(sector.sum()), potentially_visible=int((sector & visible).sum()),
            supported_visible=int((sector & visible & hit).sum()),
            supported_without_stereo_visibility=int((sector & ~visible & hit).sum()),
        )
    return scores, camera_xy, directions, aimed, shell, roi


def plot(path, source, data, target, font):
    scores, path_xy, directions, aimed, shell, roi = data
    center, (radius, _, _), *_ = target
    title, labels = 'B0 绕柱观测 · 真实相机轨迹和重建点', LABELS
    if Path(font).is_file():
        font_manager.fontManager.addfont(font)
        plt.rcParams.update({'font.family': font_manager.FontProperties(fname=font).get_name(),
                             'axes.unicode_minus': False})
        names = ('相机位置与镜头朝向', '柱面点云 · 不补未见表面', '东向 / 米', '北向 / 米',
                 ' 双目同时对准 / 在该侧采样', ' 有点支持 / 几何上可能可见',
                 '灰色为柱附近候选点，蓝色为距参考柱面 15 cm 内的点。参考圆仅用于离线评估。')
    else:
        title, labels = 'B0 pillar survey: recorded views and reconstructed points', SECTORS
        names = ('Camera position and direction', 'Pillar points, no filled surfaces', 'East / m', 'North / m',
                 ' both axes hit / pairs on side', ' supported / potentially visible',
                 'Gray: nearby candidates. Blue: within 15 cm of reference shell. Circle: offline reference only.')
    fig, (left, right) = plt.subplots(1, 2, figsize=(12.0, 6.1), layout='constrained')
    fig.suptitle(title + f'\n{source}', fontsize=16)
    left.plot(path_xy[:, 1]-center[1], path_xy[:, 0]-center[0], lw=1.7, color='#397586')
    sample = np.unique(np.linspace(0, len(path_xy)-1, min(len(path_xy), 28), dtype=int))
    left.quiver(path_xy[sample, 1]-center[1], path_xy[sample, 0]-center[0],
                directions[sample, 1], directions[sample, 0],
                color=np.where(aimed[sample], '#199267', '#92a4ac'), angles='xy', scale_units='xy', scale=3)
    for pts, color, alpha in ((roi, '#a5b1b6', .22), (shell, '#1d6482', .32)):
        right.scatter(pts[:, 1]-center[1], pts[:, 0]-center[0], c=color, s=5, alpha=alpha, edgecolors='none')
    for axis, heading in zip((left, right), names[:2]):
        axis.add_patch(Circle((0., 0.), radius, fill=False, ec='#ca552e', lw=1.3, ls='--'))
        axis.set(title=heading, xlabel=names[2], ylabel=names[3], aspect='equal')
        axis.grid(alpha=.22)
    bound = radius + PILLAR_ROI_MARGIN_M
    right.set(xlim=(-bound, bound), ylim=(-bound, bound))
    cams = ' · '.join(f'{label} {s["both_optical_axes_hit"]}/{s["camera_pairs"]}' for label, s in zip(labels, scores.values()))
    hits = ' · '.join(f'{label} {s["supported_visible"]}/{s["potentially_visible"]}' for label, s in zip(labels, scores.values()))
    left.set_title(names[0]+'\n'+cams+names[4], fontsize=10)
    right.set_title(names[1]+'\n'+hits+names[5], fontsize=10)
    right.set_xlabel(names[2]+'\n'+names[6], fontsize=9)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source', type=Path)
    cli.add_argument('candidate', type=Path)
    cli.add_argument('output', type=Path)
    cli.add_argument('--font', default='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    args = cli.parse_args()
    source = args.source.resolve()
    (db,) = (source/'raw').glob('*.db3')
    scene = source/'config_snapshot'
    odometry, trajectory = source_odometry(db), truth_poses(db)
    with np.load(args.candidate, allow_pickle=False) as candidate:
        tick, xyz = int(candidate['anchor_tick_ns'].item()), candidate['xyz']
    if tick not in odometry or xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all():
        raise ValueError('candidate requires a valid point array and exact admitted anchor')
    truth_r, truth_p = truth_at(trajectory, tick)
    est_r, est_p = odometry[tick]
    world = (truth_r * FLIP.inv() * est_r.inv()).apply(xyz - est_p) + truth_p
    snapshots, ticks, input_stats, nit = read_snapshots(db, scene/'robot.scn', trajectory, odometry)
    target = surface_targets(scene/'world.scn')['pillar_main']
    outcome = evaluate(world, target, snapshots)
    result = dict(
        source=source.name, candidate=str(args.candidate), gauge_anchor_tick_ns=tick,
        truth_use='offline actual camera positions/aim and one-pose gauge for scoring only; no truth in candidate',
        potential_visibility='both recorded camera frusta, front-facing shell, 0.65–12 m; other objects and texture are not modeled',
        aim='both physical camera axes intersect the scored shell side; not a measure of depth validity',
        support_tolerance_m=SUPPORT_M, scored_depth_m=target[1][1:], counts=outcome[0],
        stereo=dict(input_stats=input_stats, paired_calibrated_admitted_ticks=nit,
                    offline_truth_eligible_ticks=len(ticks), first_tick_ns=ticks[0], last_tick_ns=ticks[-1]),
    )
    args.output.mkdir(parents=True, exist_ok=False)
    plot(args.output/'pillar-sectors.png', source.name, outcome, target, args.font)
    payload = json.dumps(result, indent=2, allow_nan=False) + '\n'
    (args.output/'summary.json').write_text(payload)
    print(payload, end='')


if __name__ == '__main__':
    main()
