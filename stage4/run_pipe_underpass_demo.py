"""Record a known-map pipe underpass planning demo without a ROS or control connection."""

import argparse
import csv
import json
from pathlib import Path
from shutil import copyfile
from traceback import format_exc

from pipe_underpass import evaluate


SCENE = Path(__file__).resolve().parent / 'config' / 'pipe_underpass.json'


def hull(points):
    """Convex hull of a cylinder's projected ring samples for the side view."""
    points = sorted({tuple(p) for p in points})

    def chain(order):
        out = []
        for p in order:
            while len(out) >= 2:
                (x0, y0), (x1, y1) = out[-2:]
                if (x1 - x0) * (p[1] - y0) - (y1 - y0) * (p[0] - x0) > 0:
                    break
                out.pop()
            out.append(p)
        return out[:-1]

    return chain(points) + chain(reversed(points))


def plot(report, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    import numpy as np

    names = {f.name for f in font_manager.fontManager.ttflist}
    font = next((n for n in ('Noto Sans CJK SC', 'Noto Sans CJK JP', 'Droid Sans Fallback')
                 if n in names), None)

    def label(cn, en):
        return cn if font else en

    if font:
        plt.rcParams['font.family'] = font
        plt.rcParams['axes.unicode_minus'] = False

    scene = report['scene']
    case = report['cases']['underpass']
    pipe = scene['pipe']
    a, b = np.array([pipe['axis_start_ned_m'], pipe['axis_end_ned_m']])
    direction = (b - a) / np.linalg.norm(b - a)
    basis = np.eye(3)[np.argmin(np.abs(direction))]
    u = np.cross(direction, basis)
    u /= np.linalg.norm(u)
    v = np.cross(direction, u)
    theta = np.linspace(0., 2. * np.pi, 81)
    ring = pipe['radius_m'] * (np.cos(theta)[:, None] * u + np.sin(theta)[:, None] * v)
    surface = np.array([a + ring, b + ring])
    profile = np.array(hull(surface.reshape(-1, 3)[:, [0, 2]]))
    start, goal = np.array([scene['start_ned_m'], scene['goal_ned_m']])
    route = np.array(case['path_ned_m'])
    bounds = scene['bounds_ned_m']

    fig = plt.figure(figsize=(13, 5.4), layout='constrained')
    gs = fig.add_gridspec(1, 2, width_ratios=(1.25, 1.))
    side = fig.add_subplot(gs[0])
    view = fig.add_subplot(gs[1], projection='3d')
    side.fill(*profile.T, color='#d58047', alpha=.83, label=label('管道截面', 'Pipe projection'))
    if report['cases']['fixed_depth']['status'] == 'no_route':
        side.plot([start[0], goal[0]], [start[2], goal[2]], '--', lw=1.6, c='#9a4242',
                  label=label('定深直线（受阻）', 'Fixed-depth line (blocked)'))
    view.plot_surface(*np.moveaxis(surface, -1, 0), color='#d58047', alpha=.64,
                      antialiased=True, shade=True)
    if route.size:
        side.plot(route[:, 0], route[:, 2], color='#167a92', linewidth=2.8,
                  marker='o', markersize=2.4, label=label('三维 A* 路线（侧视）', '3D A* route (side view)'))
        view.plot(*route.T, color='#167a92', linewidth=2.7, marker='o', markersize=2.3)
        side.text(.025, .035,
                  label(f"最深 {case['max_depth_m']:.2f} 米   最小净距 {case['min_obstacle_clearance_m']:.2f} 米",
                        f"Max depth {case['max_depth_m']:.2f} m    Min clearance {case['min_obstacle_clearance_m']:.2f} m"),
                  transform=side.transAxes, backgroundcolor='white', fontsize=10)

    for p, color, name in ((start, '#157760', label('起点', 'Start')),
                           (goal, '#523a8d', label('终点', 'Goal'))):
        side.scatter(p[0], p[2], c=color, s=46, zorder=5)
        side.annotate(name, (p[0], p[2]), xytext=(0, 9), textcoords='offset points',
                      ha='center', fontsize=9, color=color)
        view.scatter(*p, c=color, s=34, depthshade=False)

    side.set(xlim=bounds[0], ylim=list(reversed(bounds[2])),
             xlabel=label('北向位置（米）', 'North (m)'),
             ylabel=label('深度（米，向下为正）', 'Depth (m, positive down)'),
             title=label('侧视 · 下潜后从管底绕过', 'Side view · dive under the pipe'))
    side.grid(alpha=.2)
    side.legend(loc='upper center', fontsize=8.5)
    view.set(xlim=bounds[0], ylim=bounds[1], zlim=list(reversed(bounds[2])),
             xlabel=label('北向（米）', 'North (m)'),
             ylabel=label('东向（米）', 'East (m)'),
             zlabel=label('深度（米）', 'Depth (m)'),
             title=label('三维视图', 'Three-dimensional view'))
    view.set_box_aspect([hi - lo for lo, hi in bounds])
    view.view_init(elev=20, azim=-58)
    fig.suptitle(label('管底绕行验证 · 已知仿真障碍图，仅规划',
                      'Pipe underpass verification · known synthetic map, planning only'))
    fig.savefig(destination, dpi=155)
    plt.close(fig)


def run(scene_path, out):
    out.mkdir(parents=True, exist_ok=False)
    with (out / 'run.log').open('x') as log:
        write = lambda msg: print(msg, file=log, flush=True)
        write('Known synthetic NED obstacle map. Planning only; no localization or control.')
        try:
            snapshot = out / 'config_snapshot'
            snapshot.mkdir()
            copyfile(scene_path, snapshot / 'pipe_underpass.json')
            report = evaluate(json.loads((snapshot / 'pipe_underpass.json').read_text()))
            (out / 'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
            with (out / 'route.csv').open('x', newline='') as route_csv:
                writer = csv.writer(route_csv)
                writer.writerow(('waypoint', 'north_m', 'east_m', 'depth_m'))
                for index, p in enumerate(report['cases']['underpass']['path_ned_m']):
                    writer.writerow((index, *p))
            for name, case in report['cases'].items():
                write(f"{name}: {case['status']}")
            plot(report, out / 'pipe_underpass.png')
            write(f"passed={report['passed']}")
            return 0 if report['passed'] else 1
        except Exception:
            write(format_exc())
            print(f'Failed; see {out / "run.log"}')
            return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, default=SCENE)
    parser.add_argument('--out', type=Path, required=True, help='new evidence directory')
    args = parser.parse_args()
    if args.out.exists():
        parser.error('refusing to overwrite the evidence directory')
    status = run(args.scene, args.out)
    print(args.out)
    return status


if __name__ == '__main__':
    raise SystemExit(main())
