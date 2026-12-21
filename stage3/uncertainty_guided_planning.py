"""Offline uncertainty-guided path-planning diagnostic on recorded B0 map data.

This is a prototype, not the live Nav2 planner.  It compares:
  baseline: shortest path on known-free cells
  uncertainty-guided: same A* with a calibration-informed feature-poor risk cost
and evaluates both paths with a 2-D EKF covariance model whose drift matches
the calibrated SVIn2 covariance model.  Optical point density from the real
wide_04 map is used as a visibility/feature-richness proxy.
"""

import argparse
import heapq
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'stage2'))
from covariance_calibration import XY_DRIFT_STD_PER_S


SPEED_MPS = 0.12
INITIAL_STD_M = 0.0057  # typical native local predicted std measured in the B0 audit
R_FLOOR_M = 0.015       # low measurement noise when a textured structure is visible
R_BASE_M = 0.060        # weak/no feature update uncertainty

class UncertaintyModel:
    """2-D EKF covariance proxy parameterized by the calibrated drift rate."""

    def __init__(self, speed=SPEED_MPS, initial_std=INITIAL_STD_M,
                 r_floor=R_FLOOR_M, r_base=R_BASE_M):
        self.speed = speed
        self.initial_std = initial_std
        self.r_floor = r_floor
        self.r_base = r_base

    def evaluate(self, path, feature_at):
        """path: list of (x,y); feature_at(x,y)->score in [0,1]."""
        p = np.eye(2) * self.initial_std ** 2
        t = 0.0
        length = 0.0
        features = []
        for a, b in zip(path, path[1:]):
            ds = math.dist(a, b)
            if ds <= 1e-12:
                continue
            n = max(1, int(math.ceil(ds / 0.06)))
            for k in range(n):
                u = (k + 1.0) / n
                x = a[0] + (b[0] - a[0]) * u
                y = a[1] + (b[1] - a[1]) * u
                dt = ds / n / self.speed
                t_new = t + dt
                drift_step = (XY_DRIFT_STD_PER_S**2 * (t_new**2 - t**2)) * np.eye(2)
                p = p + drift_step
                t = t_new
                f = float(np.clip(feature_at(x, y), 0.0, 1.0))
                features.append(f)
                if f > 0.05:
                    r = (self.r_floor**2 + self.r_base**2 * (1.0 - f) / max(f, 0.05)) * np.eye(2)
                    p = p - p @ np.linalg.solve(p + r, p)
            length += ds
        trace = float(np.trace(p))
        std = math.sqrt(trace)
        entropy = 0.5 * math.log(max(1e-30, float(np.linalg.det(p))))
        return dict(
            path_length_m=round(length, 3),
            elapsed_s=round(t, 3),
            mean_feature_score=round(float(np.mean(features)) if features else 0., 3),
            final_xy_std_m=round(std, 4),
            final_xy_entropy=round(entropy, 3),
            final_xy_covariance=[[round(float(p[i, j]), 7) for j in range(2)] for i in range(2)],
        )


class GridScenario:
    def __init__(self, grid, origin, resolution, feature, start, goal, clearance):
        self.grid = np.asarray(grid, dtype=np.int8)
        self.origin = np.asarray(origin, dtype=float)
        self.res = float(resolution)
        self.feature = np.asarray(feature, dtype=float)
        self.start = tuple(map(float, start))
        self.goal = tuple(map(float, goal))
        free = self.grid == 0
        if clearance > 0.:
            dist = distance_transform_edt(np.pad(free, 1), sampling=self.res)[1:-1, 1:-1]
            self.safe = free & (dist > clearance + math.sqrt(2.) * self.res / 2.)
        else:
            self.safe = free

    def cell(self, point):
        return (int(math.floor((point[1] - self.origin[1]) / self.res)),
                int(math.floor((point[0] - self.origin[0]) / self.res)))

    def center(self, cell):
        return (float(self.origin[0] + (cell[1] + .5) * self.res),
                float(self.origin[1] + (cell[0] + .5) * self.res))

    def feature_at(self, x, y):
        iy, ix = self.cell((x, y))
        if 0 <= iy < self.feature.shape[0] and 0 <= ix < self.feature.shape[1]:
            return float(self.feature[iy, ix])
        return 0.

    def plan(self, risk_weight):
        sy, sx = self.cell(self.start)
        gy, gx = self.cell(self.goal)
        if not (0 <= sy < self.safe.shape[0] and 0 <= sx < self.safe.shape[1]
                and 0 <= gy < self.safe.shape[0] and 0 <= gx < self.safe.shape[1]
                and self.safe[sy, sx] and self.safe[gy, gx]):
            return None
        h, w = self.safe.shape
        dirs = [(-1, 0, 1.), (1, 0, 1.), (0, -1, 1.), (0, 1, 1.),
                (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
                (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
        def heur(y, x):
            dy, dx = abs(y - gy), abs(x - gx)
            return ((dy + dx) + (math.sqrt(2) - 2.) * min(dy, dx)) * self.res
        pq = [(heur(sy, sx), 0., (sy, sx))]
        best = {(sy, sx): 0.}
        parent = {}
        while pq:
            _, g, u = heapq.heappop(pq)
            if g != best.get(u):
                continue
            if u == (gy, gx):
                cells = [u]
                while u in parent:
                    u = parent[u]
                    cells.append(u)
                cells.reverse()
                path = [self.start] + [self.center(c) for c in cells[1:-1]] + [self.goal]
                return path
            uy, ux = u
            for dy, dx, step in dirs:
                v = (uy + dy, ux + dx)
                if not (0 <= v[0] < h and 0 <= v[1] < w) or not self.safe[v]:
                    continue
                cost = step * self.res * (1.0 + risk_weight * (1.0 - float(self.feature[v])))
                nd = g + cost
                if nd < best.get(v, 1e18):
                    best[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd + heur(*v), nd, v))
        return None


def fit_feature_grid(grid, origin, res, cloud_xyz, cloud_source, sigma=3.0):
    p = cloud_xyz[cloud_source == 1]
    ix = np.floor((p[:, 0] - origin[0]) / res).astype(int)
    iy = np.floor((p[:, 1] - origin[1]) / res).astype(int)
    ok = (ix >= 0) & (ix < grid.shape[1]) & (iy >= 0) & (iy < grid.shape[0])
    counts = np.zeros(grid.shape, dtype=float)
    np.add.at(counts, (iy[ok], ix[ok]), 1.)
    smoothed = gaussian_filter(counts, sigma=sigma)
    return smoothed / (smoothed + 0.5)


def synthetic_scenario():
    res = 0.1
    grid = np.zeros((60, 100), dtype=np.int8)
    # obstacle block forces either a short upper detour or a longer lower detour
    grid[23:30, 40:60] = 100
    feature = np.full(grid.shape, 0.05)
    feature[0:20, 10:90] = 0.90  # textured lower band; upper detour stays feature-poor
    return GridScenario(grid, (0., 0.), res, feature, (0.5, 2.7), (9.5, 2.7), .10)


def run_scenario(name, scenario, risk_weight):
    model = UncertaintyModel()
    baseline = scenario.plan(0.0)
    guided = scenario.plan(risk_weight)
    result = dict(name=name, risk_weight=risk_weight,
                  baseline=model.evaluate(baseline, scenario.feature_at) if baseline else None,
                  uncertainty_guided=model.evaluate(guided, scenario.feature_at) if guided else None,
                  same_path=(baseline == guided))
    if baseline:
        result['baseline']['path_xy'] = [[round(x, 3), round(y, 3)] for x, y in baseline]
    if guided:
        result['uncertainty_guided']['path_xy'] = [[round(x, 3), round(y, 3)] for x, y in guided]
    if baseline and guided:
        b, g = result['baseline'], result['uncertainty_guided']
        result['comparison'] = dict(
            length_change_pct=round(100. * (g['path_length_m'] / b['path_length_m'] - 1.), 2),
            feature_score_change_pct=round(100. * (g['mean_feature_score'] / max(b['mean_feature_score'], 1e-9) - 1.), 2),
            final_std_change_pct=round(100. * (g['final_xy_std_m'] / b['final_xy_std_m'] - 1.), 2),
            final_std_reduction_pct=round(100. * (1. - g['final_xy_std_m'] / b['final_xy_std_m']), 2),
        )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path,
                        default=ROOT / 'evidence/phase3/B0_live_opti_wide_04/export/stitched_octomap_grid.npz')
    parser.add_argument('--cloud', type=Path,
                        default=ROOT / 'evidence/phase3/B0_live_opti_wide_04/export/final_fused_map.npz')
    parser.add_argument('--start', nargs=2, type=float, default=(1.29, 0.03))
    parser.add_argument('--goal', nargs=2, type=float, default=(7.47, 0.27))
    parser.add_argument('--clearance', type=float, default=0.,
                        help='extra free-cell clearance for the offline prototype; 0 uses known-free cells only')
    parser.add_argument('--risk-weight', type=float, default=1.0)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()

    real_result = None
    real_tradeoff = []
    if args.map.is_file() and args.cloud.is_file():
        m = np.load(args.map)
        cloud = np.load(args.cloud)
        feature = fit_feature_grid(m['grid'], m['origin'][:2], float(m['resolution']),
                                   cloud['xyz'], cloud['source'])
        real = GridScenario(m['grid'], m['origin'][:2], float(m['resolution']), feature,
                            args.start, args.goal, args.clearance)
        baseline = real.plan(0.0)
        for weight in (0.5, 1.0, 2.0, 5.0, 10.0):
            guided = real.plan(weight)
            if baseline and guided:
                model = UncertaintyModel()
                b = model.evaluate(baseline, real.feature_at)
                g = model.evaluate(guided, real.feature_at)
                real_tradeoff.append(dict(
                    risk_weight=weight,
                    path_length_m=g['path_length_m'],
                    length_change_pct=round(100. * (g['path_length_m'] / b['path_length_m'] - 1.), 2),
                    final_xy_std_m=g['final_xy_std_m'],
                    final_std_reduction_pct=round(100. * (1. - g['final_xy_std_m'] / b['final_xy_std_m']), 2),
                ))
        real_result = run_scenario('B0_wide_04_real_map', real, args.risk_weight)
    synthetic_scenario_obj = synthetic_scenario()
    synthetic_result = run_scenario('synthetic_branching_map', synthetic_scenario_obj, 2.0)
    synthetic_tradeoff = []
    for weight in (0.5, 1.0, 2.0, 5.0, 10.0):
        res = run_scenario('synthetic_branching_map', synthetic_scenario_obj, weight)
        if res.get('comparison'):
            synthetic_tradeoff.append(dict(risk_weight=weight, **res['comparison']))
    output = dict(
        model=dict(speed_m_s=SPEED_MPS, initial_std_m=INITIAL_STD_M,
                   xy_drift_std_per_s_m=XY_DRIFT_STD_PER_S,
                   r_floor_m=R_FLOOR_M, r_base_m=R_BASE_M,
                   note='2-D EKF covariance proxy; optical point density is a visibility proxy, not a calibrated sensor model'),
        real_map=real_result,
        real_map_tradeoff=real_tradeoff,
        synthetic_map=synthetic_result,
        synthetic_map_tradeoff=synthetic_tradeoff,
    )
    text = json.dumps(output, indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
