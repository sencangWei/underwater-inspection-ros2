import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[1] / "experiments" / "audits"))
_sys.path.insert(0, str(_Path(__file__).resolve().parents[1] / "experiments" / "probes"))
"""Plot offline body-frame velocity observability and measured side-pillar scan timing."""

import argparse
import csv
import json
from pathlib import Path
import sqlite3
from xml.etree import ElementTree as ET

import numpy as np

from audit_t2_lateral_capture import scene_targets
from run_t2_sector_capture import TOPIC
from t2_planar_sonar_map import NS, read_topic, source_ns


def load_geometry(capture, score):
    from nav_msgs.msg import Odometry

    summary = json.loads((score/'summary.json').read_text())
    origin = summary['task_start_ns']
    fits = [row for row in map(json.loads, (score/'staged-registrations.jsonl').read_text().splitlines())
            if 'velocity_mode_audit' in row and 22 < (row['reference_ns']-origin)/NS < 25]
    if not fits:
        raise ValueError("no audited first middle-window fit")
    fit = fits[0]
    weak = min(fit['velocity_mode_audit'], key=lambda row: row['ratio'])
    if weak.get('weak_ned_ne_offline') is None:
        raise ValueError("the weakest direction was not defined")
    bag, = (capture/'raw').glob('*.db3')
    with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro', uri=True) as db:
        truth = read_topic(db, TOPIC+'/odometry', Odometry)
    if any(m.header.frame_id != 'world_ned' for m in truth):
        raise ValueError("expected offline NED fixture truth")
    times = np.array([source_ns(m.header.stamp) for m in truth])
    path = np.array([[m.pose.pose.position.x, m.pose.pose.position.y] for m in truth])
    at = np.array([np.interp(fit['reference_ns'], times, col) for col in path.T])
    mid = (times >= origin + 19*NS) & (times <= origin + 29*NS)
    targets = scene_targets(ET.parse(capture/'config_snapshot/world.scn'))
    with (score/'staged-beam-geometry.csv').open() as stream:
        selected = [row for row in csv.DictReader(stream)
                    if fit['native_start_ns'] <= int(row['source_ns']) <= fit['support_last_ns']]
    return fit, weak, at, path[mid], targets, selected


def plot(capture, score, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    fit, weak, at, path, targets, selected = load_geometry(capture, score)
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False})
    fig, (geo, scan) = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
    colors = {'pillar_main':'#17718a','pillar_side':'#9a5730'}
    for name, (center, radius, _) in targets.items():
        geo.add_patch(Circle(center[:2][::-1], radius, facecolor=colors[name], alpha=.55, linewidth=0))
        geo.text(center[1], center[0]+radius+.12, '主柱' if name == 'pillar_main' else '侧柱', ha='center')
    geo.plot(path[:, 1], path[:, 0], color='#4a5967', label='夹具轨迹（仅评测）')
    geo.scatter(*at[::-1], color='#983547', s=24)
    vector = np.asarray(weak['weak_ned_ne_offline'])[::-1]
    geo.annotate('', xy=at[::-1]+1.12*vector, xytext=at[::-1]-1.12*vector,
                 arrowprops=dict(arrowstyle='<->',color='#983547',lw=2.3))
    geo.text(*(at[::-1]+.32), '弱位移轴', color='#983547')
    geo.set(title='弱位移轴基本沿机体前后', xlabel='东（米）',ylabel='北（米）')
    geo.set_aspect('equal', adjustable='datalim')
    geo.legend(loc='lower left', frameon=False, fontsize=8)

    bounds = fit['sector_native_bins']
    scan.plot([float(r['task_s']) for r in selected], [int(r['bearing_bin']) for r in selected],
              color='#a8afb6', linewidth=1, label='实际机械扫束')
    for name, color in colors.items():
        rows = [r for r in selected if r['confirmed_target'] == name]
        scan.scatter([float(r['task_s']) for r in rows], [int(r['bearing_bin']) for r in rows],
                     s=13,color=color,label='主柱回波' if name == 'pillar_main' else '侧柱回波',zorder=4)
    scan.axhline(bounds[1], color='#983547', linestyle='--',lw=1)
    scan.set(title='侧柱回波集中在 −20 格折返点附近',xlabel='任务时间（秒）',ylabel='机械角度格')
    scan.legend(loc='lower right', frameon=False, fontsize=8)
    for ax in (geo, scan):
        ax.grid(alpha=.18)
    fig.suptitle('T2 #04 · 前后位移为什么难估计',fontsize=15)
    if out.exists():
        raise ValueError("use a new plot output or explicitly remove the prior artifact")
    fig.savefig(out,dpi=170)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('capture','score','out'):
        parser.add_argument(key,type=Path)
    args = parser.parse_args()
    plot(args.capture.resolve(),args.score.resolve(),args.out.resolve())
