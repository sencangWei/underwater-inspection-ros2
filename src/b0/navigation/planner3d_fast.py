"""Experimental fast joint 3-D A* planner over a certified planning volume.

Same API and semantics as ``Planner3D`` but with a padded flat occupancy grid,
precomputed move offsets and integer-state bookkeeping: 3-6x faster on the B0
measured volume.  Kept on the experimental branch only (not wired into the
official runner/defaults).
"""
import heapq
import math

import numpy as np

from ..mapping.volume import CertifiedSpace


class FastPlanner3D:
    def __init__(self, volume, clearance, *, preferred_depth=2.1, z_min=1.5,
                 z_max=3.5, max_slope=1.0, z_weight=0.35, snap_radius_m=0.5,
                 heuristic_weight=1.0):
        self.volume = volume
        self.cert = CertifiedSpace(volume, clearance)
        self.safe = self.cert.safe
        self.step = float(volume.step)
        self.origin = np.asarray(volume.origin, dtype=float)
        self.shape = self.safe.shape
        self.nx, self.ny, self.nz = self.shape
        self.zlo = max(0, int(round((z_min - self.origin[2]) / self.step)))
        self.zhi = min(self.nz, int(round((z_max - self.origin[2]) / self.step)))
        if self.zhi <= self.zlo:
            raise ValueError('empty depth band')
        self.preferred_depth = float(preferred_depth)
        self.max_slope = float(max_slope)
        self.z_weight = float(z_weight)
        self.snap_radius_m = float(snap_radius_m)
        self.heuristic_weight = float(heuristic_weight)
        self.dynamic_blocked = None
        self._pnx, self._pny, self._pnz = self.nx + 2, self.ny + 2, self.nz + 2
        pad = np.zeros((self._pnx, self._pny, self._pnz), dtype=bool)
        band = np.zeros((self.nx, self.ny, self.nz), dtype=bool)
        band[:, :, self.zlo:self.zhi] = True
        pad[1:-1, 1:-1, 1:-1] = self.safe & band
        self.safe_pad = pad
        self._safe_flat = pad.reshape(-1).tobytes()
        zs = self.origin[2] + (np.arange(self._pnz - 2) + 0.5) * self.step
        zpen = self.z_weight * np.abs(zs - self.preferred_depth)
        self._zpen = [0.0] + [float(v) for v in zpen] + [0.0]
        moves = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if (dx, dy) == (0, 0):
                        continue
                    if abs(dz) > self.max_slope * math.hypot(dx, dy) + 1e-9:
                        continue
                    off = (dx * self._pny + dy) * self._pnz + dz
                    moves.append((off, dz, self.step * math.hypot(math.hypot(dx, dy), dz)))
        self.moves = moves

    def _padded_index(self, idx):
        ix, iy, iz = idx
        return (ix + 1) * self._pny * self._pnz + (iy + 1) * self._pnz + (iz + 1)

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
                    if not (0 <= ix < self.nx and 0 <= iy < self.ny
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
        first = self._nearest_safe(start)
        last = self._nearest_safe(goal)
        if first is None or last is None:
            return []
        start_idx, start_pt = first
        goal_idx, goal_pt = last
        if start_idx == goal_idx:
            return [start_pt]
        allowed = self._safe_flat
        if self.dynamic_blocked is not None:
            pad = self.safe_pad.copy()
            dyn = np.asarray(self.dynamic_blocked, dtype=bool)
            if dyn.shape == (self.nx, self.ny):
                pad[1:-1, 1:-1, 1:-1] &= ~dyn[:, :, None]
            allowed = pad.reshape(-1).tobytes()
        pny, pnz = self._pny, self._pnz
        s = self._padded_index(start_idx)
        gidx = self._padded_index(goal_idx)
        gx, gy, gz = goal_idx[0] + 1, goal_idx[1] + 1, goal_idx[2] + 1
        step = self.step
        hw = self.heuristic_weight
        zpen = self._zpen
        moves = self.moves
        INF = float('inf')
        gscore = {s: 0.0}
        parent = {}
        h0 = hw * step * math.sqrt((start_idx[0] - goal_idx[0]) ** 2 +
                                   (start_idx[1] - goal_idx[1]) ** 2 +
                                   (start_idx[2] - goal_idx[2]) ** 2)
        heap = [(h0, 0.0, s)]
        expanded = 0
        found = False
        push = heapq.heappush
        pop = heapq.heappop
        sqrt = math.sqrt
        while heap and expanded < max_expansions:
            _, g, cur = pop(heap)
            if g > gscore.get(cur, INF) + 1e-12:
                continue
            if cur == gidx:
                found = True
                break
            expanded += 1
            q, iz = divmod(cur, pnz)
            ix, iy = divmod(q, pny)
            for off, dz, move_cost in moves:
                nidx = cur + off
                if not allowed[nidx]:
                    continue
                ng = g + move_cost + zpen[iz + dz]
                if ng >= gscore.get(nidx, INF):
                    continue
                gscore[nidx] = ng
                parent[nidx] = cur
                nq, niz = divmod(nidx, pnz)
                nix, niy = divmod(nq, pny)
                ddx = nix - gx; ddy = niy - gy; ddz = niz - gz
                h = hw * step * sqrt(ddx * ddx + ddy * ddy + ddz * ddz)
                push(heap, (ng + h, ng, nidx))
        if not found:
            return []
        cells = [gidx]
        while cells[-1] != s:
            cells.append(parent[cells[-1]])
        cells.reverse()
        dense = []
        for c in cells:
            q, iz = divmod(c, pnz)
            ix, iy = divmod(q, pny)
            dense.append(tuple(float(self.origin[k] + (v - 0.5) * step)
                               for k, v in enumerate((ix, iy, iz))))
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


__all__ = ["FastPlanner3D"]
