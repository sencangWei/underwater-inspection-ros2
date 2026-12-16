"""Diagnostic XY-only scan matching. No truth, pose publication or map mutation."""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree


def sample(points, size=.025):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError('expected finite xyz')
    _, ids = np.unique(np.floor(points / size), axis=0, return_index=True)
    return points[ids]


def observable_step(normals, residual):
    weights = .012 / np.maximum(.012, np.abs(residual))
    lhs = normals.T * weights
    values, basis = np.linalg.eigh(lhs @ normals)
    keep = values > max(1., .08 * values[-1])
    directions = basis[:, keep]
    step = -directions @ ((directions.T @ lhs @ residual) / values[keep])
    return step, int(keep.sum())


class PillarShadow:
    """Freeze the first pass, then match the last three observed scans."""
    def __init__(self):
        self.reference = []
        self.recent = deque(maxlen=3)
        self.last = -1
        self.tree = None
        self.epoch = None

    def feed(self, stamp, epoch, xyz, phase, *, initial_xy=None):
        if stamp <= self.last or (self.epoch is not None and epoch != self.epoch):
            raise ValueError('non-monotonic stamp or odometry reset')
        self.last, self.epoch = stamp, epoch
        if phase == 'upper' and self.tree is None:
            self.reference.append(sample(xyz))
            return
        if phase == 'descent' and self.tree is None and self.reference:
            target = sample(np.concatenate(self.reference))
            self.reference.clear()
            if len(target) < 20:
                raise ValueError('insufficient reference')
            dist, idx = cKDTree(target).query(target, k=16)
            patches = target[idx]
            patches -= patches.mean(axis=1, keepdims=True)
            values, axes = np.linalg.eigh(patches.transpose(0, 2, 1) @ patches)
            normals = axes[:, :, 0]
            good = ((dist[:, -1] < .12) & (values[:, 0] < .1 * values[:, 1])
                    & (np.abs(normals[:, 2]) < .4))
            self.normals = normals[good]
            self.tree = cKDTree(target[good])
            return
        if phase != 'lower' or self.tree is None:
            raise ValueError('invalid pass order')
        self.recent.append(sample(xyz))
        points = np.concatenate(self.recent)
        if len(points) < 100:
            return dict(reason='sparse')
        shift = np.zeros(2) if initial_xy is None else np.array(initial_xy, dtype=float, copy=True)
        if shift.shape != (2,) or not np.isfinite(shift).all() or np.linalg.norm(shift) > .08:
            raise ValueError("invalid initial horizontal shift")
        for _ in range(6):
            moved = points + np.r_[shift, 0.]
            dist, ids = self.tree.query(moved, distance_upper_bound=.09)
            matched = np.isfinite(dist)
            if matched.sum() < 100 or matched.mean() < .15:
                return dict(reason='coverage')
            ids = ids[matched]
            normals = self.normals[ids]
            delta = moved[matched] - self.tree.data[ids]
            residual = np.sum(normals * delta, axis=1)
            step, rank = observable_step(normals[:, :2], residual)
            if not rank:
                return dict(reason='degenerate')
            shift += step
            if np.linalg.norm(shift) > .08:
                return dict(reason='limit')
            if np.linalg.norm(step) < .0005:
                return dict(reason='candidate', shift_m=shift.tolist(), rank=rank,
                            coverage=float(matched.mean()), median_m=float(np.median(abs(residual))))
        return dict(reason='unconverged')
