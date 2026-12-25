"""Compare frozen stereo geometry with idealized side profiles and their union.

The optical input is the sealed B0 simulation replay product. Acoustic ranges
are simulated first hits on finite pillars, not an Omniscan device recording.
Truth is used only for this sensor simulation and independent map evaluation.
"""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

from audit_rear_pillar_coverage import read_snapshots, sectors
from local_mapping_odom import FLIP
from omniscan_profile_fixture import cast_profile
from reconstruct_stereo_surface import read_poses
from render_observed_surface import export_ply
from score_surface_reconstruction import SUPPORT_M, observable, score, surface_targets, truth_at, truth_poses


CELL_M = .06
PROFILE = dict(yaw_deg=-90., down_deg=30., fan_deg=90., along_deg=.8, min_range_m=.3, max_range_m=6.)
TARGETS = ('pillar_main', 'pillar_side')


def cell_indices(points):
    return np.floor(points / CELL_M).astype(np.int64)


def repeated_points(points, ticks):
    """One original return per voxel with hits at two or more source ticks."""
    cells, first, inv = np.unique(cell_indices(points), axis=0, return_index=True, return_inverse=True)
    if not len(cells):
        return points, ticks
    oldest = np.full(len(first), np.iinfo(np.int64).max)
    newest = np.zeros(len(first), dtype=np.int64)
    np.minimum.at(oldest, inv, ticks)
    np.maximum.at(newest, inv, ticks)
    accepted = first[oldest != newest]
    return points[accepted], ticks[accepted]


def fuse(stereo, sonar):
    """Keep all stereo geometry, append only acoustic returns in new voxels."""
    optical_cells = set(map(tuple, cell_indices(stereo['xyz'])))
    added = np.array([tuple(k) not in optical_cells for k in cell_indices(sonar['xyz'])], dtype=bool)
    common = set(map(tuple, cell_indices(sonar['xyz'][~added])))
    mask = np.array([3 if tuple(k) in common else 1 for k in cell_indices(stereo['xyz'])], dtype=np.uint8)
    return dict(xyz=np.concatenate((stereo['xyz'], sonar['xyz'][added].astype(stereo['xyz'].dtype, copy=False))),
                rgb=np.concatenate((stereo['rgb'], sonar['rgb'][added])), faces=stereo['faces'],
                source_mask=np.concatenate((mask, np.full(int(added.sum()), 2, dtype=np.uint8)))), int(added.sum())


def acoustic_profiles(world, trajectory, poses, first, last, profile):
    scene = ET.parse(world)
    cylinders = []
    for name in TARGETS:
        obj = scene.find(f".//static[@name='{name}'][@type='cylinder']")
        tf = obj.find('world_transform')
        if not np.allclose(np.fromstring(tf.get('rpy'), sep=' '), 0.):
            raise ValueError('fixture expects vertical cylinders')
        n,e,d = np.fromstring(tf.get('xyz'), sep=' ')
        size = obj.find('dimensions')
        half = float(size.get('height')) / 2
        cylinders.append(((n,e), float(size.get('radius')), d-half, d+half))
    mapped, provenance, placement_error = [], [], []
    attempted = populated = missing_truth = 0
    first_rot, first_pos = truth_at(trajectory, min(poses))
    est_pos, est_rot, _ = poses[min(poses)]
    alignment = first_rot * FLIP.inv() * est_rot.inv()
    for tick, (pos, rot, _epoch) in sorted(poses.items()):
        if not first <= tick <= last:
            continue
        attempted += 1
        try:
            render_rot, render_pos = truth_at(trajectory, tick)
        except ValueError:
            missing_truth += 1
            continue
        # A simulator uses physical pose to generate body-frame measurements.
        # Map placement uses the recorded estimate only, as for optical points.
        local = cast_profile(render_pos, render_rot.as_matrix(), cylinders, **profile)
        if len(local):
            placed = pos + rot.apply(FLIP.apply(local))
            mapped.append(placed)
            # Score the effect of placement separately from the generated returns.
            anchored = alignment.apply(placed-est_pos)+first_pos
            placement_error.extend(np.linalg.norm(anchored-(render_rot.apply(local)+render_pos), axis=1))
            provenance.extend([tick] * len(local))
            populated += 1
    raw = np.concatenate(mapped) if mapped else np.empty((0, 3))
    pts, ticks = repeated_points(raw, np.asarray(provenance, dtype=np.int64))
    return dict(xyz=pts, rgb=np.tile(np.array((31, 125, 165), dtype=np.uint8), (len(pts), 1)),
                faces=np.empty((0, 3), dtype=np.int32), source_mask=np.full(len(pts), 2, dtype=np.uint8),
                source_tick_ns=ticks), dict(attempted_profiles=attempted, nonempty_profiles=populated,
                                           missing_renderer_pose=missing_truth, raw_endpoints=len(raw),
                                           repeated_voxel_endpoints=len(pts),
                                           anchored_placement_error_median_m=float(np.median(placement_error))
                                           if placement_error else None)


def support_mask(xyz, target):
    center, (radius, lo, hi), patches, _, _ = target
    radial_error = abs(np.linalg.norm(xyz[:, :2]-center[:2], axis=1) - radius)
    good = xyz[(radial_error<=SUPPORT_M) & (xyz[:, 2]>=lo) & (xyz[:, 2]<=hi)]
    return np.isfinite(cKDTree(good).query(patches, distance_upper_bound=SUPPORT_M)[0])


def plot_comparison(path, clouds):
    from matplotlib import font_manager, pyplot as plt

    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus': False})
    fig, axes = plt.subplots(2, 3, figsize=(12, 8), layout='constrained',
                             subplot_kw={'projection':'3d', 'proj_type':'ortho'})
    fig.suptitle('同一 B0 位姿 · 双目录包与模拟声学剖面', fontsize=17)
    bounds = ((1., 6.4), (-3.0, 3.0), (-6.2, -.7))
    for row, azim in zip(axes, (-126, 44)):
        for ax, (label, cloud) in zip(row, clouds):
            xyz = cloud['xyz']
            ax.scatter(*xyz.T, c=cloud['rgb']/255, s=3, alpha=.85, depthshade=False)
            ax.set(xlim=bounds[0], ylim=bounds[1], zlim=bounds[2],
                   xlabel='前向 / 米', ylabel='左向 / 米', zlabel='高度 / 米')
            ax.set_box_aspect([hi-lo for lo,hi in bounds])
            ax.view_init(elev=20, azim=azim)
            ax.set_title(f'{label} · {len(xyz):,} 点')
    fig.savefig(path, dpi=140)
    plt.close(fig)


def acoustic_window(first, last, begin=None, end=None):
    start = first if begin is None else begin
    stop = last if end is None else end
    if not first <= start <= stop <= last:
        raise ValueError('acoustic phase must stay within the common capture window')
    return start, stop


def run(source, stereo_path, metadata_path, out, *, starboard=False, acoustic_begin=None, acoustic_end=None):
    meta = json.loads(metadata_path.read_text())
    anchor, first, last = (int(meta[k]) for k in ('anchor_tick_ns','first_camera_source_ns','last_camera_source_ns'))
    with np.load(stereo_path, allow_pickle=False) as optical:
        if (str(optical['frame'])!='stage3_odom' or int(optical['anchor_tick_ns'])!=anchor
                or not anchor <= first <= last):
            raise ValueError('optical product and time window must share the exact recorded anchor')
        stereo = {k: optical[k] for k in ('xyz','rgb','faces')}
    stereo['source_mask'] = np.ones(len(stereo['xyz']), dtype=np.uint8)
    (db,) = (source/'raw').glob('*.db3')
    with sqlite3.connect(db.as_uri()+'?mode=ro', uri=True) as sql:
        poses = read_poses(sql)
    if anchor!=min(poses) or last not in poses:
        raise ValueError('archive does not match the optical path time window')
    trajectory = truth_poses(db)
    snapshot = source/'config_snapshot'
    world = snapshot/'world.scn'
    acoustic_start, acoustic_stop = acoustic_window(first, last, acoustic_begin, acoustic_end)
    settings = {**PROFILE, 'yaw_deg': 90. if starboard else PROFILE['yaw_deg']}
    sonar, profile = acoustic_profiles(world, trajectory, poses, acoustic_start, acoustic_stop, settings)
    merged, added = fuse(stereo, sonar)
    clouds = {'stereo': stereo, 'acoustic': sonar, 'fused': merged}
    snapshots,*_ = read_snapshots(db, snapshot/'robot.scn', trajectory, {t for t in poses if first<=t<=last})
    ref_rot, ref_pos = truth_at(trajectory, anchor)
    est_pos, est_rot, _ = poses[anchor]
    correction = ref_rot * FLIP.inv() * est_rot.inv()
    aligned = {label: correction.apply(cloud['xyz']-est_pos)+ref_pos for label,cloud in clouds.items()}
    metrics = {}
    for name, target in surface_targets(world).items():
        if name not in TARGETS:
            continue
        visible = observable(target[2], target[3], snapshots)
        rear = sectors(target[3][:, :2])==0
        covered = {label: support_mask(x, target) for label,x in aligned.items()}
        metrics[name] = {
            'coverage': {label: dict(
                score(x, target, visible),
                supported_any=int(covered[label].sum()),
                rear_supported_any=int((covered[label]&rear).sum()),
                supported_outside_potential_stereo_fov=int((covered[label]&~visible).sum()))
                for label,x in aligned.items()},
            'added_fused_patches': int((covered['fused']&~covered['stereo']).sum()),
            'added_fused_rear_patches': int((covered['fused']&~covered['stereo']&rear).sum()),
        }
    out.mkdir(parents=True, exist_ok=False)
    for label, cloud in clouds.items():
        np.savez_compressed(out/f'{label}.npz', **cloud, frame='stage3_odom', anchor_tick_ns=anchor)
        export_ply(out/f'{label}.ply', cloud)
    report = dict(scope='independent B0 optical reconstruction and idealized Omniscan-like pillar geometry; no sonar hardware',
                  first_source_ns=first, last_source_ns=last, acoustic_start_ns=acoustic_start, acoustic_end_ns=acoustic_stop,
                  optical_keyframes=int(meta['frames']),
                  profile_fixture=settings, profile_counts=profile,
                  source_optical_sha256=sha256(stereo_path.read_bytes()).hexdigest(),
                  vertices={k:len(v['xyz']) for k,v in clouds.items()},
                  acoustic_vertices_added=added, fusion_voxel_m=CELL_M, metrics=metrics,
                  optical_geometry_preserved=bool(np.array_equal(merged['xyz'][:len(stereo['xyz'])],stereo['xyz'])),
                  production_map_modified=False, generated_free_cells=0, commands_published=False)
    (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    plot_comparison(out/'three-arm-3d.png', [('录包双目',stereo),('模拟声呐',sonar),('光声融合',merged)])
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('source','stereo','metadata','output'):
        parser.add_argument(name, type=Path)
    parser.add_argument('--starboard', action='store_true', help='single-variable mount-direction diagnostic')
    parser.add_argument('--acoustic-begin-ns', type=int, help='include acoustic profiles only from this source time')
    parser.add_argument('--acoustic-end-ns', type=int, help='include acoustic profiles only until this source time')
    a=parser.parse_args()
    result = run(a.source.resolve(), a.stereo, a.metadata, a.output, starboard=a.starboard,
                 acoustic_begin=a.acoustic_begin_ns, acoustic_end=a.acoustic_end_ns)
    print(json.dumps(result, indent=2, allow_nan=False))
