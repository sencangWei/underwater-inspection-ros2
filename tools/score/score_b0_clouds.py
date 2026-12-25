"""Offline known-structure geometry check; never connects truth to ROS/DDS."""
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

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation, Slerp

from local_mapping_odom import source_ns
from sonar_cloud import sonar_mount
from stereo_rig import read_stereo_rig


def bag_messages(bag_db, topic):
    with sqlite3.connect(f'{bag_db.as_uri()}?mode=ro', uri=True) as db:
        yield from db.execute('SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY timestamp', (topic,))


def truth_poses(db_path):
    values = {}
    for raw, in bag_messages(db_path, '/bluerov2/odometry'):
        msg = deserialize_message(raw, Odometry)
        if msg.header.frame_id != 'world_ned':
            raise ValueError('unexpected offline truth frame')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values[source_ns(msg.header.stamp)] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
    ticks = np.array(sorted(values), dtype=np.int64)
    xyz, quaternions = zip(*(values[t] for t in ticks))
    rot = Slerp((ticks - ticks[0]) / 1e9, Rotation.from_quat(quaternions))
    return ticks, np.asarray(xyz), rot


def sensor_points(samples, key, window, clock0, truth, mount):
    ticks, p, rotations = truth
    result, frames = [], 0
    for i, row in enumerate(samples[f'{key}_frames']):
        t = row['tick_ns']
        if not window[0] <= (t-clock0)/1e9 <= window[1]:
            continue
        j = ticks.searchsorted(t)
        if j == 0 or j == len(ticks) or ticks[j]-ticks[j-1] > 35_000_000:
            continue
        xyz = samples[f'{key}_xyz'][samples[f'{key}_offset'][i]:samples[f'{key}_offset'][i+1]]
        if key == 'stereo':
            xyz = xyz[(xyz[:, 2] >= .65) & (xyz[:, 2] <= 12.)]
        frac = (t-ticks[j-1])/(ticks[j]-ticks[j-1])
        pos = p[j-1] + frac * (p[j] - p[j-1])
        base_xyz = mount[1].apply(xyz) + mount[0]
        result.append(rotations((t-ticks[0])/1e9).apply(base_xyz) + pos)
        frames += 1
    return (np.concatenate(result) if result else np.empty((0, 3))), frames


def structure_snapshot(scene):
    root = ET.parse(scene)
    known = {}
    for name in ('pillar_main', 'pillar_side', 'storage_crate', 'inspection_panel', 'panel_frame'):
        obj = root.find(f'.//static[@name="{name}"]')
        wt, dims = obj.find('world_transform'), obj.find('dimensions')
        if np.linalg.norm(np.fromstring(wt.attrib['rpy'], sep=' ')) > 1e-7:
            raise ValueError('this B0 axis-aligned structure scorer does not handle rotated objects')
        size = float(dims.attrib['radius']) if obj.get('type') == 'cylinder' else np.fromstring(dims.attrib['xyz'], sep=' ')
        known[name] = (np.fromstring(wt.attrib['xyz'], sep=' '), size)
    return known


def pillar_diagnostic(points, pillar):
    center, radius = pillar
    distance = np.linalg.norm(points[:, :2] - center[:2], axis=1)
    # Report both the within-shell fraction and signed residuals. This is an
    # overlay diagnostic, not an unbiased error model or a whole-cloud score.
    vertical = (points[:, 2] >= 1.) & (points[:, 2] <= 5.5)
    crop = vertical & (distance <= radius + .75)
    residual = distance[crop] - radius
    if not len(residual):
        return dict(crop_points=0)
    return dict(crop_points=len(residual), fraction_within_0_15_m=float(np.mean(np.abs(residual) <= .15)),
                signed_median_m=float(np.median(residual)), absolute_p95_m=float(np.percentile(np.abs(residual), 95)))


def rate_report(fields):
    if len(fields) < 2:
        return dict(frames=len(fields), source_hz=0.)
    t = fields['tick_ns']
    return dict(frames=len(t), nonempty=int(np.count_nonzero(fields['retained_points'])),
                source_hz=(len(t)-1)*1e9/int(t[-1]-t[0]), source_median_period_ms=float(np.median(np.diff(t))/1e6),
                receive_hz=(len(t)-1)*1e9/int(fields['receive_ns'][-1]-fields['receive_ns'][0]),
                frame_ids=sorted(set(map(str, fields['frame']))))


def paint_geometry(ax, structures):
    for center, size in structures.values():
        patch = (Circle((center[1], center[0]), size, fill=False) if np.isscalar(size) else
                 Rectangle((center[1]-size[1]/2, center[0]-size[0]/2), size[1], size[0], fill=False))
        patch.set(edgecolor='black', linewidth=1.)
        ax.add_patch(patch)
    ax.set(xlim=(-4.6, 4.6), ylim=(-6., 6.), xlabel='East (m)', ylabel='North (m)', aspect='equal')
    ax.grid(alpha=.23)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    args = ap.parse_args()
    run = args.run.resolve()
    meta = json.loads((run / 'run_metadata.json').read_text())
    source = Path(meta['input_run'])
    (db,) = (source/'raw').glob('*.db3')
    from sensor_msgs.msg import CameraInfo
    first, = next(bag_messages(db, '/bluerov2/stereo/left/camera_info'))
    clock0 = source_ns(deserialize_message(first, CameraInfo).header.stamp)
    poses = truth_poses(db)
    samples = np.load(run / 'cloud_samples.npz')
    if not len(samples['stereo_frames']) or not len(samples['sonar_frames']):
        raise ValueError('both actual ROS cloud output streams are required')
    scene = run/'config_snapshot'
    left = read_stereo_rig(scene/'robot.scn')[0]['left']
    p, r = sonar_mount(scene/'robot.scn')
    mounts = {'stereo': (left.position, left.rotation), 'sonar': (p, Rotation.from_matrix(r))}
    structures = structure_snapshot(scene/'world.scn')
    windows = {'supported_static': (1.3, 4.3), 'slow_moving': (10., 16.)}
    summary = dict(source_run=source.name, feedback_source=meta['feedback_source'], truth_role='offline sensor/extrinsic structure overlay only',
                   stream_rates={key: rate_report(samples[key+'_frames']) for key in mounts}, windows={})
    with (run/'cloud_frames.csv').open('x') as out:
        out.write('stream,source_tick_ns,receive_monotonic_ns,width,height,retained_xyz,frame\n')
        for key in (*mounts, 'map'):
            if f'{key}_frames' in samples:
                for row in samples[f'{key}_frames']:
                    out.write(','.join((key, *map(str, row))) + '\n')
    fig, axes = plt.subplots(2, 2, figsize=(10, 11), constrained_layout=True)
    for axrow, (label, window) in zip(axes, windows.items()):
        summary['windows'][label] = dict(first_image_relative_s=window)
        for ax, (key, mount) in zip(axrow, mounts.items()):
            xyz, frames = sensor_points(samples, key, window, clock0, poses, mount)
            report = dict(frames=frames, plotted_xyz=len(xyz), pillar_main=pillar_diagnostic(xyz, structures['pillar_main']))
            summary['windows'][label][key] = report
            p = poses[1][((poses[0]-clock0)/1e9 >= window[0]) & ((poses[0]-clock0)/1e9 <= window[1])]
            ax.scatter(xyz[:, 1], xyz[:, 0], c=xyz[:, 2], s=2 if key == 'stereo' else 14, cmap='viridis',
                       vmin=.8, vmax=5.8, alpha=.35 if key == 'stereo' else .9, rasterized=True)
            ax.plot(p[:, 1], p[:, 0], color='tab:red', linewidth=2, marker='.', markersize=1)
            paint_geometry(ax, structures)
            ax.set_title(f'{label.replace("_", " ")} · {key} · {frames} frames/beams')
    fig.suptitle('B0 known-structure overlay · truth pose used offline only\nPlan view · black = scene geometry · red = reference vehicle path')
    fig.savefig(run/'known-structure-overlay.png', dpi=130)
    plt.close(fig)

    if 'map_frames' in samples:
        summary['rtabmap_cloud'] = rate_report(samples['map_frames'])
        if len(samples['map_frames']):
            xyz = samples['map_xyz'][samples['map_offset'][-2]:samples['map_offset'][-1]]
            fig, ax = plt.subplots(figsize=(9, 6), constrained_layout=True)
            sc = ax.scatter(xyz[:, 0], xyz[:, 1], c=xyz[:, 2], s=3, cmap='viridis', rasterized=True)
            fig.colorbar(sc, ax=ax, label='local z (m)')
            ax.axis('equal')
            ax.set(xlabel='local X (m)', ylabel='local Y (m)', title='B0 RTAB-Map stitched stereo map · external SVIn2 pose')
            fig.savefig(run/'rtabmap-map-snapshot.png', dpi=130)
            plt.close(fig)
    if 'grid' in samples:
        grid = samples['grid']
        summary['latest_octomap_grid'] = dict(dimensions=list(grid.shape[::-1]), resolution_m=float(samples['grid_resolution']),
                                              frame=str(samples['grid_frame']), occupied=int(np.count_nonzero(grid > 0)),
                                              free=int(np.count_nonzero(grid == 0)), unknown=int(np.count_nonzero(grid < 0)))
        if 'grid_frames_ns' in samples:
            stamps = samples['grid_frames_ns']
            summary['latest_octomap_grid']['updates'] = len(stamps)
            if len(stamps) > 1:
                summary['latest_octomap_grid']['receive_hz'] = (len(stamps)-1)*1e9/int(stamps[-1,1]-stamps[0,1])
    (run/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
