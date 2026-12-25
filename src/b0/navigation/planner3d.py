"""Joint 3-D A* planner over a certified three-state planning volume.

Plans (x, y, z) together in the ``CertifiedSpace`` voxel lattice: every move is
restricted to safe voxels and a max depth-slope; a preferred depth is a soft
cost.  This replaces the 2-D Nav2 path + 1-D depth-profile DP with one search
and returns a 3-D path whose consecutive segments all satisfy ``edge_free``.
"""
import heapq
import math

import numpy as np

from ..mapping.volume import CertifiedSpace


class Planner3D:
    def __init__(self, volume, clearance, *, preferred_depth=2.1, z_min=1.5,
                 z_max=3.5, max_slope=1.0, z_weight=0.35, snap_radius_m=0.5):
        self.volume = volume
        self.cert = CertifiedSpace(volume, clearance)
        self.safe = self.cert.safe
        self.step = float(volume.step)
        self.origin = np.asarray(volume.origin, dtype=float)
        self.shape = self.safe.shape
        self.zlo = max(0, int(round((z_min - self.origin[2]) / self.step)))
        self.zhi = min(self.shape[2], int(round((z_max - self.origin[2]) / self.step)))
        if self.zhi <= self.zlo:
            raise ValueError('empty depth band')
        self.preferred_depth = float(preferred_depth)
        self.max_slope = float(max_slope)
        self.z_weight = float(z_weight)
        self.snap_radius_m = float(snap_radius_m)
        # Optional 2-D (nx, ny) mask of dynamically blocked columns (live slab),
        # replaced by the caller on every refresh.
        self.dynamic_blocked = None

    def _center(self, idx):
        return tuple(float(self.origin[k] + (idx[k] + 0.5) * self.step) for k in range(3))

    def _nearest_safe(self, point):
        base = [int(math.floor((point[k] - self.origin[k]) / self.step)) for k in range(3)]
        r = max(1, int(math.ceil(self.snap_radius_m / self.step)))
        best = None
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                for dz in range(-r, r + 1):
                    ix, iy, iz = base[0] + dx, base[1] + dy, base[2] + dz
                    if not (0 <= ix < self.shape[0] and 0 <= iy < self.shape[1]
                            and self.zlo <= iz < self.zhi):
                        continue
                    if not self.safe[ix, iy, iz]:
                        continue
                    c = self._center((ix, iy, iz))
                    d = math.dist(c, point)
                    if d <= self.snap_radius_m and (best is None or d < best[0]):
                        best = (d, (ix, iy, iz), c)
        return None if best is None else (best[1], best[2])

    def plan(self, start, goal, *, max_expansions=800000):
        """Return a list of (north, east, depth) points, or [] when unreachable."""
        first = self._nearest_safe(start)
        last = self._nearest_safe(goal)
        if first is None or last is None:
            return []
        start_idx, start_pt = first
        goal_idx, goal_pt = last
        if start_idx == goal_idx:
            return [start_pt]
        step = self.step
        safe = self.safe
        pref = self.preferred_depth
        moves = [(dx, dy, dz) for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                 for dz in (-1, 0, 1) if (dx, dy) != (0, 0)
                 and abs(dz) <= self.max_slope * math.hypot(dx, dy) + 1e-9]
        if not moves:
            return []
        moves = [(dx, dy, dz, step * math.hypot(math.hypot(dx, dy), dz)) for dx, dy, dz in moves]

        def z_pen(iz):
            z = self.origin[2] + (iz + 0.5) * step
            return self.z_weight * abs(z - pref)

        def heuristic(idx):
            return step * math.dist(idx, goal_idx)

        open_heap = [(heuristic(start_idx), 0.0, start_idx)]
        gscore = {start_idx: 0.0}
        parent = {}
        expanded = 0
        found = False
        while open_heap and expanded < max_expansions:
            _, g, cur = heapq.heappop(open_heap)
            if g > gscore.get(cur, math.inf) + 1e-12:
                continue
            if cur == goal_idx:
                found = True
                break
            expanded += 1
            ix, iy, iz = cur
            for dx, dy, dz, move_cost in moves:
                nx, ny, nz = ix + dx, iy + dy, iz + dz
                if not (0 <= nx < self.shape[0] and 0 <= ny < self.shape[1]
                        and self.zlo <= nz < self.zhi):
                    continue
                if not safe[nx, ny, nz]:
                    continue
                if self.dynamic_blocked is not None and self.dynamic_blocked[nx, ny]:
                    continue
                ng = g + move_cost + z_pen(nz)
                if ng >= gscore.get((nx, ny, nz), math.inf):
                    continue
                gscore[(nx, ny, nz)] = ng
                parent[(nx, ny, nz)] = cur
                heapq.heappush(open_heap, (ng + heuristic((nx, ny, nz)), ng, (nx, ny, nz)))
        if not found:
            return []
        cells = [goal_idx]
        while cells[-1] != start_idx:
            cells.append(parent[cells[-1]])
        cells.reverse()
        dense = [self._center(c) for c in cells]
        return self._shorten(dense)

    def _shorten(self, pts, lookahead=40):
        out = [pts[0]]
        i = 0
        while i + 1 < len(pts):
            j = min(len(pts) - 1, i + lookahead)
            while j > i + 1:
                a, b = pts[i], pts[j]
                horiz = math.hypot(b[0] - a[0], b[1] - a[1])
                if (abs(b[2] - a[2]) <= self.max_slope * horiz + 1e-9
                        and self.cert.edge_free(a, b)):
                    break
                j -= 1
            out.append(pts[j])
            i = j
        return out


__all__ = ["Planner3D"]
