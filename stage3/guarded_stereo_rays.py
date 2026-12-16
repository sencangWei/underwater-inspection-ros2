"""Offline three-state evidence from causal stereo rays. No truth or ROS I/O."""

from itertools import product

import numpy as np


STEP_M = .10
MIN_VIEW_SHIFT_M = .12
MIN_VIEW_TIME_NS = 600_000_000
DEPTH_LIMIT_M = 5.
GUARD_VOXELS = tuple(product(range(-1, 2), repeat=3))


def free_depth(z, fb):
    """Shorten the optical-axis depth by pose allowance and stereo quantization."""
    return np.maximum(0., z - .12 - .5 * z*z / fb)


def navigation_depth(z, fb):
    """Additional disparity allowance for LR-checked rays without patch support.

    The 0.85 px consistency threshold is a trial allowance, not a calibrated
    disparity-error bound. Never use these prefixes alone for collision clearance.
    """
    if not np.isfinite(fb) or fb<=0:
        raise ValueError('invalid focal length times baseline')
    return np.maximum(0.,z-.12-.85*z*z/fb)


def reserve_voxel_end(optical_depth, directions, step=STEP_M):
    """Reserve a half voxel diagonal in metric distance at the free ray end."""
    ray_scale = np.linalg.norm(directions,axis=1)
    return np.maximum(0.,optical_depth - np.sqrt(3.)*step/(2.*ray_scale))


def independently_repeated(center, tick, old_centers, old_ticks):
    return ((tick - old_ticks >= MIN_VIEW_TIME_NS)
            & (np.linalg.norm(center - old_centers, axis=-1) >= MIN_VIEW_SHIFT_M))


class RayGrid:
    """Samples only measured prefixes. Rejected rays never vote on free cells."""

    def __init__(self, lower, upper, step=STEP_M):
        self.step = step
        self.origin = step * (np.floor(np.asarray(lower)/step) - 2)
        self.shape = tuple((np.ceil((np.asarray(upper)-self.origin)/step) + 3).astype(int))
        n = int(np.prod(self.shape))
        if n > 8_000_000 or n < 1:
            raise ValueError('unbounded stereo evidence grid')
        self.occupied = np.zeros(n, dtype=bool)
        self.guard = np.zeros(n, dtype=bool)
        self.free = np.zeros(n, dtype=bool)
        self.first_observer = np.full(n, -1, dtype=np.int32)

    def ijk(self, xyz):
        idx = np.floor((xyz - self.origin)/self.step).astype(np.int64)
        if ((idx < 0) | (idx >= self.shape)).any():
            raise ValueError('ray escaped the evidence grid')
        return idx

    def keys(self, idx):
        return np.ravel_multi_index(np.moveaxis(idx, -1, 0), self.shape)

    def xyz(self, flat):
        return self.origin + (np.column_stack(np.unravel_index(flat, self.shape)) + .5)*self.step

    def prefixes(self, center, directions, limits, veto=None):
        """Sample at half-voxel or finer spacing; a guarded prefix rejects the entire ray."""
        allowed = limits > 0.
        cells = []
        for start in range(0, len(limits), 256):
            sl = slice(start, start+256)
            depth = limits[sl]
            vec = directions[sl]
            scale = np.linalg.norm(vec, axis=1)
            distance = depth*scale
            n = np.maximum(1, np.ceil(distance / (.5*self.step)).astype(int))
            s = np.arange(1, n.max()+1)
            fraction = (s[None,:]-.5)/n[:,None]
            active = (s[None,:] <= n[:,None]) & (depth[:,None] > 0.)
            j, k = np.where(active)
            xyz = center + (depth[j]*fraction[j,k])[:,None]*vec[j]
            keys = self.keys(self.ijk(xyz))
            if veto is not None:
                bad = np.unique(j[veto[keys]])
                allowed[start+bad] = False
                keys = keys[allowed[start+j]]
            cells.append(np.unique(keys))
        return allowed, np.unique(np.concatenate(cells)) if cells else np.empty(0, dtype=np.int64)

    def add_hits(self, xyz):
        idx = np.unique(self.ijk(xyz), axis=0)
        self.occupied[self.keys(idx)] = True
        # Bounds reserve a two-cell pad even for the extreme measured point.
        neighbors = (idx[:,None,:] + GUARD_VOXELS).reshape((-1,3))
        self.guard[self.keys(neighbors)] = True

    def add_free(self, keys, frame, centers, ticks, *, repeated):
        seen = self.first_observer[keys]
        if not repeated:
            self.free[keys] = True
            return
        old = seen >= 0
        self.first_observer[keys[~old]] = frame
        if old.any():
            match = independently_repeated(centers[frame], ticks[frame], centers[seen[old]], ticks[seen[old]])
            self.free[keys[old][match]] = True

    def volume(self, *, guarded=False, hits_only=False):
        voxels = np.full(len(self.occupied), -1, dtype=np.int8)
        if not hits_only:
            voxels[self.free & ~(self.guard if guarded else self.occupied)] = 0
        voxels[self.occupied] = 1
        return voxels.reshape(self.shape)
