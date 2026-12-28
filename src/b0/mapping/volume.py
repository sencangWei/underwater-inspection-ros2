"""Plan in a measured or synthetic three-state NED volume, with unknown blocked."""

import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from .grid_astar import grid_astar


UNKNOWN, FREE, OCCUPIED = -1, 0, 1


class Volume:
    """Voxel indices are (north, east, depth); origin is the outer corner."""

    def __init__(self, voxels, origin, step, frame):
        voxels = np.asarray(voxels)
        self.origin = np.asarray(origin, dtype=float)
        if (frame != 'local_ned' or voxels.ndim != 3 or not all(voxels.shape)
                or self.origin.shape != (3,) or not np.isfinite(self.origin).all()
                or not math.isfinite(step) or step <= 0
                or not np.isin(voxels, [UNKNOWN, FREE, OCCUPIED]).all()):
            raise ValueError('expected a finite three-state local_ned voxel volume')
        self.voxels = np.array(voxels, dtype=np.int8, copy=True)
        self.step = float(step)

    @classmethod
    def read(cls, path):
        with np.load(path, allow_pickle=False) as d:
            return cls(d['voxels'], d['origin_ned_m'], float(d['resolution_m']), str(d['frame']))

    def write(self, path, source):
        np.savez_compressed(path, voxels=self.voxels, origin_ned_m=self.origin,
                            resolution_m=self.step, frame='local_ned', source=source)

    def index(self, point):
        return tuple(np.floor((np.asarray(point) - self.origin) / self.step).astype(int))

    def center(self, index):
        return tuple(self.origin + self.step * (np.asarray(index) + .5))


class CertifiedSpace:
    def __init__(self, volume, clearance):
        if not math.isfinite(clearance) or clearance <= 0:
            raise ValueError('expected a positive vehicle radius plus margin')
        self.volume = volume
        free = volume.voxels == FREE
        # EDT is center-to-center. Two half diagonals bound the distances
        # from the traversed and blocked cell centers to arbitrary points.
        distances = distance_transform_edt(np.pad(free, 1), sampling=volume.step)
        self.limit = clearance + math.sqrt(3.) * volume.step
        self.safe = free & (distances[1:-1, 1:-1, 1:-1] > self.limit)

    def clearance_counts(self, point):
        """Explain contains() using the same cell centres, including unknown exterior."""
        v = self.volume
        n = math.ceil(self.limit / v.step)
        offsets = np.indices((2*n+1,)*3).reshape(3,-1).T - n
        indices = offsets[np.linalg.norm(offsets * v.step, axis=1) <= self.limit] + v.index(point)
        inside = np.all((indices >= 0) & (indices < v.voxels.shape), axis=1)
        cells = v.voxels[tuple(indices[inside].T)]
        free, occupied = int((cells == FREE).sum()), int((cells == OCCUPIED).sum())
        return dict(total=len(indices), free=free, occupied=occupied,
                    unknown=len(indices)-free-occupied)

    def contains(self, point):
        i = self.volume.index(point)
        return all(0 <= k < n for k, n in zip(i, self.safe.shape)) and bool(self.safe[i])

    def edge_free(self, a, b):
        if not self.contains(a) or not self.contains(b):
            return False
        va = (np.asarray(a) - self.volume.origin) / self.volume.step
        vb = (np.asarray(b) - self.volume.origin) / self.volume.step
        delta = vb - va
        cuts = {0., 1.}
        for x, y, d in zip(va, vb, delta):
            if abs(d) > 1e-12:
                cuts.update((k - x) / d for k in range(math.floor(min(x, y)) + 1, math.ceil(max(x, y))))
        cuts = sorted(t for t in cuts if 0. <= t <= 1.)
        # Each open interval lies in one certified voxel. The distance
        # certificate covers the full voxel, including its boundary faces.
        return all(self.contains(self.volume.origin + self.volume.step * (va + .5 * (t + u) * delta))
                   for t, u in zip(cuts, cuts[1:]) if u > t + 1e-12)

    def plan(self, start, goal, *, fixed_depth=False):
        if (any(len(p) != 3 or not all(map(math.isfinite, p)) for p in (start, goal))
                or fixed_depth and not math.isclose(start[2], goal[2], abs_tol=1e-9)):
            raise ValueError('expected finite NED endpoints at the requested depth')
        if not self.contains(start) or not self.contains(goal):
            return []
        if fixed_depth:
            # Keep 2D search at the original depth, not a nearby voxel center.
            first, last = (tuple((*self.volume.center(self.volume.index(p))[:2], start[2]))
                           for p in (start, goal))
        else:
            first, last = [self.volume.center(self.volume.index(p)) for p in (start, goal)]
        route = grid_astar(first, last, self.volume.step, self.edge_free, fixed_depth=fixed_depth)
        if not route:
            return []
        endpoints = [tuple(start), *route, tuple(goal)]
        result = [endpoints[0]]
        for point in endpoints[1:]:
            if math.dist(result[-1], point) > 1e-9:
                result.append(point)
        if not all(self.edge_free(a, b) for a, b in zip(result, result[1:])):
            return []
        return result


class FixedDepthSpace:
    """Conservative 2D clearance over an already projected three-state slab."""

    def __init__(self, volume, cells, clearance):
        if (cells.shape != volume.voxels.shape[:2] or not math.isfinite(clearance)
                or clearance <= 0 or not np.isin(cells, (UNKNOWN, FREE, OCCUPIED)).all()):
            raise ValueError('invalid fixed-depth clearance projection')
        self.volume = volume
        free = cells == FREE
        distances = distance_transform_edt(np.pad(free, 1), sampling=volume.step)
        self.safe = free & (distances[1:-1, 1:-1] > clearance + math.sqrt(2.) * volume.step)

    def contains(self, point):
        ix, iy, _ = self.volume.index(point)
        return bool(0 <= ix < self.safe.shape[0] and 0 <= iy < self.safe.shape[1] and self.safe[ix, iy])

    edge_free = CertifiedSpace.edge_free


class EndpointSpace:
    """Join measured endpoints to the original certified grid with swept clearance."""

    def __init__(self, volume, clearance, *, lazy=False):
        if not math.isfinite(clearance) or clearance <= 0:
            raise ValueError('expected a positive vehicle radius plus margin')
        self.volume = volume
        self.radius = clearance
        self._grid = None if lazy else CertifiedSpace(volume, clearance)

    @property
    def grid(self):
        if self._grid is None:
            self._grid = CertifiedSpace(self.volume, self.radius)
        return self._grid

    @property
    def safe(self):
        return self.grid.safe

    def _box_clear(self, a, b):
        # The segment lies in [low, high]. Measure this box against *closed*
        # blocked voxels. This lower bound also covers unsampled points.
        v = self.volume
        low, high = np.minimum(a, b), np.maximum(a, b)
        margin = self.radius + 1e-9
        if (np.any(low - margin <= v.origin)
                or np.any(high + margin >= v.origin + v.step * np.array(v.voxels.shape))):
            return False
        first = np.asarray(v.index(low - margin))
        last = np.asarray(v.index(high + margin))
        block = v.voxels[tuple(slice(i, j + 1) for i, j in zip(first, last))]
        lower = v.origin + (np.argwhere(block != FREE) + first) * v.step
        gap = np.maximum(np.maximum(lower - high, low - (lower + v.step)), 0.)
        return not np.any(np.sum(gap * gap, axis=1) <= margin * margin)

    def contains(self, point):
        return self.grid.contains(point) or self._box_clear(point, point)

    def edge_free(self, a, b):
        # Reused routes often need only a handful of local boxes. The same
        # swept test covers both endpoints. Fall back to EDT on ambiguity.
        if self._grid is None:
            if not self._box_clear(a, a) or not self._box_clear(b, b):
                return self.grid.edge_free(a, b)
            return self._swept_clear(a, b) or self.grid.edge_free(a, b)
        if self.grid.edge_free(a, b):
            return True
        if not self.contains(a) or not self.contains(b):
            return False
        return self._swept_clear(a, b)

    def _swept_clear(self, a, b):
        # Subdivision tightens the bound without replacing it by point sampling.
        count = max(1, math.ceil(math.dist(a, b) / self.volume.step))
        points = np.linspace(a, b, count + 1)
        return all(self._box_clear(p, q) for p, q in zip(points, points[1:]))

    def _join(self, point):
        if self.grid.contains(point):
            return tuple(point)
        v = self.volume
        index = np.array(v.index(point))
        lo = np.maximum(0, index - 3)
        nearby = self.safe[tuple(slice(i, j + 4) for i, j in zip(lo, index))]
        centers = v.origin + (np.argwhere(nearby) + lo + .5) * v.step
        for i in np.argsort(np.linalg.norm(centers - point, axis=1)):
            if self.edge_free(point, centers[i]):
                return tuple(centers[i])
        return None

    def plan(self, start, goal, *, fixed_depth=False):
        if fixed_depth:
            return self.grid.plan(start, goal, fixed_depth=True)
        if not self.contains(start) or not self.contains(goal):
            return []
        if self.edge_free(start, goal):
            return [tuple(start), tuple(goal)]
        first, last = self._join(start), self._join(goal)
        if first is None or last is None:
            return []
        route = self.grid.plan(first, last)
        if not route:
            return []
        if math.dist(first, start):
            route.insert(0, tuple(start))
        if math.dist(last, goal):
            route.append(tuple(goal))
        return route


__all__ = [
    "CertifiedSpace",
    "EndpointSpace",
    "FixedDepthSpace",
    "FREE",
    "OCCUPIED",
    "UNKNOWN",
    "Volume",
]
