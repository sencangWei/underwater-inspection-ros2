"""Score archived and new display clouds in the same offline simulator gauge."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[3]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

from hashlib import sha256
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
E = HERE.parent
sys.path.insert(0, str(ROOT/'stage3'))
from local_mapping_odom import FLIP
from pipe_ideal_scene import Terrain, load_scene
from score_surface_reconstruction import camera_snapshots, observable, score, source_odometry, surface_targets, truth_at, truth_poses


CASES = {
    'targeted': ('B0_svin2_side_pillar_survey_01', 'B0_ray_parallax_targeted_02'),
    'long': ('B0_svin2_multiview_survey_02', 'B0_ray_parallax_long_02'),
    'contour': ('B0_svin2_contour_survey_01', 'B0_ray_parallax_contour_02'),
}
PILLARS = ('pillar_main', 'pillar_side')
CLOUD = 'stereo_surface_ray_parallax.npz'
EMPTY = {
    'between_pillars': ((-.40, -2., 1.40), (.35, 4., 3.50)),
    'above_pillars': ((-3.50, -2., -.30), (3.40, 4.8, .45)),
}


def sha(path):
    digest = sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def floor_depth(terrain, xyz):
    """Exact same triangular heightfield convention as Terrain.intersections."""
    if terrain.inverse_rotation.magnitude() > 1e-9:
        raise ValueError('expected horizontal source heightfield axes')
    z = terrain.z
    xy = (xyz[:, :2]-terrain.position[:2])/terrain.xy_step + (np.array(z.shape[::-1])-1.)/2.
    i, j = np.floor(xy).astype(int).T
    valid = (i >= 0) & (i < z.shape[1]-1) & (j >= 0) & (j < z.shape[0]-1)
    i, j = i[valid], j[valid]
    u, v = xy[valid].T - (i, j)
    a, b, c, d = z[j, i], z[j, i+1], z[j+1, i], z[j+1, i+1]
    depth = np.full(len(xyz), np.nan)
    depth[valid] = terrain.position[2] + np.where(u+v <= 1, a+u*(b-a)+v*(c-a), b+c-d+u*(d-c)+v*(d-b))
    return depth


def audit_case(label, source, old):
    source = E/source
    world = source/'config_snapshot/world.scn'
    robot = source/'config_snapshot/robot.scn'
    (raw,) = (source/'raw').glob('*.db3')
    old = E/old/'reconstruction'
    new = HERE/f'recon-{label}'
    before, after = (json.loads((path/'summary.json').read_text()) for path in (old, new))
    assert before['views'] == after['views'] and before['anchor_tick_ns'] == after['anchor_tick_ns']
    assert Path(before['source_run']).resolve() == Path(after['source_run']).resolve() == source
    assert {**before['parameters'], 'orientation_min': .65} == after['parameters']
    tick = before['anchor_tick_ns']
    odom, truth = source_odometry(raw), truth_poses(raw)
    lr, lp = odom[tick]
    wr, wp = truth_at(truth, tick)
    gauge = wr*FLIP.inv()*lr.inv()
    targets = surface_targets(world)
    cameras = camera_snapshots(raw, robot, truth, odom)
    visible = {k: observable(t[2], t[3], cameras) for k, t in targets.items()}
    terrain = next(surface for surface in load_scene(world).surfaces if isinstance(surface, Terrain))
    point_clouds, variants = {}, {}
    paths = {'baseline': old/CLOUD, 'directional': new/CLOUD,
             'prior_radius': E/f'B0_surface_display_{label}_01/protected_surface.npz'}
    for name, path in paths.items():
        with np.load(path, allow_pickle=False) as archive:
            assert str(archive['frame']) == 'stage3_odom' and int(archive['anchor_tick_ns']) == tick
            points = gauge.apply(archive['xyz']-lp)+wp
        floor = floor_depth(terrain, points)
        point_clouds[name] = points
        counts = {k: int(((points >= lo) & (points <= hi)).all(1).sum()) for k, (lo, hi) in EMPTY.items()}
        parts = {}
        for pillar in PILLARS:
            target = targets[pillar]
            center, (radius, zlo, zhi), *_ = target
            radial = np.linalg.norm(points[:, :2]-center[:2], axis=1)-radius
            crop = (points[:, 2] >= zlo) & (points[:, 2] <= zhi) & (radial <= .75)
            lower = crop & (points[:, 2] >= 4.5) & (points[:, 2] < 5.5)
            residual = radial[crop]
            off = lower & (np.abs(radial) > .15)
            parts[pillar] = dict(diameter_m=2*radius, **score(points, target, visible[pillar]),
                                 signed_radial_p05_p95_m=np.percentile(residual, (5, 95)).tolist() if len(residual) else None,
                                 outward_off_band_points=int((residual > .15).sum()),
                                 inward_off_band_points=int((residual < -.15).sum()),
                                 lower_band_points=int((lower & (np.abs(radial) <= .15)).sum()),
                                 lower_off_band_points=int(off.sum()),
                                 lower_off_band_within_0_15_m_of_seabed=int((off & (np.abs(points[:, 2]-floor) <= .15)).sum()))
        variants[name] = dict(path=str(path.relative_to(ROOT)), sha256=sha(path), total_points=len(points),
                              reference_empty_counts=counts, pillars=parts)
    return dict(source=source.name, raw_bag_sha256=sha(raw), pose_tick=tick,
                selected_views=before['views'], potential_visibility_stereo_pairs=len(cameras),
                original_accepted_depth_pixels=before['counts']['lr_texture_points'],
                directional_accepted_depth_pixels=after['counts']['lr_texture_points'], variants=variants), point_clouds, targets


def paint(arms, targets, result):
    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig, axes = plt.subplots(2, 2, figsize=(10.4, 9.0), sharex=True, sharey=True, layout='constrained')
    for i, (pillar, title) in enumerate(zip(PILLARS, ('主柱', '侧柱'))):
        center, (r, lo, hi), *_ = targets[pillar]
        for j, (arm, tag) in enumerate((('baseline', '原双目重建'), ('directional', '方向纹理过滤'))):
            ax = axes[i, j]
            points = arms[arm]
            residual = np.linalg.norm(points[:, :2]-center[:2], axis=1)-r
            keep = (points[:, 2] >= lo) & (points[:, 2] <= hi) & (residual <= .75)
            points, residual = points[keep], residual[keep]
            good = np.abs(residual) <= .15
            x = points[:, 0]-center[0]
            for mask, color in ((~good, '#df7c47'), (good, '#1b7790')):
                ax.scatter(x[mask], points[mask, 2], s=5, c=color, alpha=.58, linewidths=0)
            ax.axvline(-r, c='#37474f', lw=1, ls='--')
            ax.axvline(r, c='#37474f', lw=1, ls='--')
            stats = result['variants'][arm]['pillars'][pillar]
            ax.set_title(f'{title} · {tag}\n距参考柱面超过 15 cm 的点 {stats["off_band_points"]} 个', fontproperties=font, fontsize=11)
            ax.set(xlim=(-1.55, 1.55), ylim=(5.65, .9), aspect='equal', facecolor='#f5f7fa')
            ax.grid(alpha=.2)
    for ax in axes[-1]:
        ax.set_xlabel('距该柱中心的北向偏移（m）', fontproperties=font)
    for ax in axes[:, 0]:
        ax.set_ylabel('深度（m）', fontproperties=font)
    fig.suptitle('同一 B0 录包 · 同一估计位姿 · 同比例', fontproperties=font, fontsize=15)
    fig.supxlabel('蓝色为距参考柱面 15 cm 内，橙色为邻域外带点，虚线为真实柱径投影。真值只参与评分。', fontproperties=font, fontsize=9)
    fig.savefig(HERE/'same-scale-pillar-overlay.png', dpi=155)
    plt.close(fig)


if __name__ == '__main__':
    report = {}
    for case, (source, older) in CASES.items():
        report[case], variants, targets = audit_case(case, source, older)
        if case == 'targeted':
            paint(variants, targets, report[case])
    with (HERE/'comparison.json').open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print('Compared three independent archived inputs using shared geometry, poses and stereo range.')
