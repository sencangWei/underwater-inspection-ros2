"""Show same-epoch occupancy and measured pillar depth without filling unknown."""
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

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
import numpy as np


def plot(source, output, font):
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus': False})
    summary = json.loads((source / 'summary.json').read_text())['same_epoch_as_reported_snapshot']
    with np.load(source / 'paired-grids.npz', allow_pickle=False) as data:
        xy = data['xy']
        center = data['pillar_center']
        radius = float(data['pillar_radius'])
        keys = [('raw', '原始占据栅格'), ('depth_band', '当前深度切片'),
                ('structural_band', '切片 + 连续两层'), ('repeat_view_screen', '原栅格 + 双目重复观测'),
                ('positive_ray_screen', '原栅格 + 正向射线证据')]
        keys = [(key, name) for key, name in keys if key in data]
        fig, axes = plt.subplots(1, len(keys), figsize=(4.4 * len(keys), 5.3))
        fig.subplots_adjust(left=.055, right=.985, bottom=.20, top=.77, wspace=.34)
        region = np.max(np.abs(xy - center), axis=-1) <= .65
        for axis, (key, title) in zip(axes, keys):
            lattice = data[key]
            for value, color in [(-1, '#e2e8f0'), (0, '#89c8af'), (1, '#2e5161')]:
                points = xy[region & (lattice == value)]
                axis.scatter(*points.T, s=89, marker='s', color=color, edgecolors='none')
            axis.add_patch(Circle(center, radius, fill=False, ec='#cf421f', lw=2, ls='--'))
            axis.add_patch(Circle(center, .35, fill=False, ec='#cf421f', lw=1, ls=':'))
            m = summary[key]
            axis.set_title(f"{title}\n柱身 {m['core_occupied']}/{m['core_cells']} · 外环占据 {m['ring_occupied']}/{m['ring_cells']}",
                           fontsize=14)
            axis.set(xlim=(center[0]-.64, center[0]+.64), ylim=(center[1]-.64, center[1]+.64),
                     xlabel='北向 / 米', ylabel='东向 / 米', aspect='equal')
        fig.suptitle('B1 #08 同一时刻 · 原始测量与占据处理', fontsize=18, y=.97)
        handles = [Line2D([], [], marker='s', ls='', color=color, label=label)
                   for color, label in [('#2e5161', '占据'), ('#89c8af', '已观测空闲'), ('#e2e8f0', '未知')]]
        handles.append(Line2D([], [], ls='--', color='#cf421f', label='真值柱边界 · 只用于评估'))
        fig.legend(handles=handles, loc='lower center', ncol=4, frameon=False)
        fig.savefig(output, dpi=150)
        plt.close(fig)


def plot_surface(source, output):
    with np.load(source / 'paired-grids.npz', allow_pickle=False) as data:
        center = data['pillar_center']
        radius = float(data['pillar_radius'])
        native = data['cloud'][data['cloud_inside_body_band']]
        stereo = data['stereo_confirmed']
    fig, axes = plt.subplots(2, 2, figsize=(8, 8.5), layout='constrained')
    fig.suptitle('B1 #08 · 近柱观测表面，不对柱背补面\n红虚线为柱面真值边界，仅用于离线对照', fontsize=16)
    for col, (cloud, title, color) in enumerate(
        [(native, '原在线点云', '#447187'), (stereo, '双目重复确认的表面样本', '#14866d')]
    ):
        relative = cloud[:, :2] - center
        close = np.linalg.norm(relative, axis=-1) <= .35
        top, side = axes[:, col]
        top.scatter(*relative[close].T, s=7, alpha=.35, color=color, edgecolors='none')
        top.add_patch(Circle((0., 0.), radius, fill=False, ec='#cf421f', lw=1.5, ls='--'))
        top.set(title=title, xlim=(-.37, .37), ylim=(-.37, .37), aspect='equal',
                xlabel='相对柱心北向 / 米', ylabel='相对柱心东向 / 米')
        side.scatter(relative[close, 0], cloud[close, 2], s=7, alpha=.25, color=color, edgecolors='none')
        for boundary in (-radius, radius):
            side.axvline(boundary, color='#cf421f', lw=1.5, ls='--')
        side.set(xlim=(-.37, .37), ylim=(3.01, 1.9), xlabel='相对柱心北向 / 米', ylabel='深度 / 米')
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--font', default='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    parser.add_argument('--surface-output', type=Path)
    args = parser.parse_args()
    plot(args.source, args.output, args.font)
    if args.surface_output:
        plot_surface(args.source, args.surface_output)
