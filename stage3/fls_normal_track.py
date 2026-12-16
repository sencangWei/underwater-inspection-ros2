"""Causal horizontal normal constraints from revisited vertical FLS profiles."""
from collections import deque
import numpy as np
from pillar_range_track import vertical_return


class NormalTrack:
    """Sparse, frozen first observations. Never infer heading or along-wall motion."""
    def __init__(self):
        self.reference = deque(maxlen=3000)
        self.pending = deque(maxlen=3)
        self.shift = np.zeros(2)
        self.last = None
        self.epoch = None

    def reject(self, reason):
        self.pending.clear()
        return reason

    def observe(self, stamp, epoch, points):
        if not epoch or (self.epoch is not None and epoch != self.epoch):
            raise ValueError('invalid or changed odometry epoch')
        if self.last is not None:
            if stamp <= self.last:
                raise ValueError('nonmonotonic FLS stamp')
            if stamp-self.last > 800_000_000:
                self.pending.clear()
        self.last, self.epoch = stamp, epoch
        xy = vertical_return(points) if np.isfinite(points).all() else None
        if xy is None:
            return self.reject('no_vertical_profile')
        query = xy+self.shift
        if not self.reference:
            self.reference.append((stamp, query))
            return self.reject('new_surface')
        times, positions = zip(*self.reference)
        offsets = np.asarray(positions)-query
        d = np.linalg.norm(offsets, axis=1)
        old = np.asarray(times) <= stamp-12_000_000_000
        near = old & (d < .17)
        if near.sum() < 6:
            if d.min() > .012 and not np.any(old & (d < .10)):
                self.reference.append((stamp, query))
            return self.reject('new_surface')
        patch = offsets[near]
        center = patch.mean(axis=0)
        _, _, axes = np.linalg.svd(patch-center, full_matrices=False)
        tangent, normal = axes
        span = patch @ tangent
        if span.min() > -.05 or span.max() < .05:
            return self.reject('edge')
        if np.percentile(abs((patch-center) @ normal),90) > .018:
            return self.reject('ambiguous')
        residual = center @ normal
        if abs(residual) > .10:
            return self.reject('outlier')
        self.pending.append((normal, residual*normal+self.shift))
        if len(self.pending) < 3:
            return 'collecting'
        if any(abs(n @ normal) < .94 for n,_ in self.pending):
            return self.reject('turn')
        errors = [(target-self.shift) @ normal for _,target in self.pending]
        if np.ptp(errors) > .035:
            return self.reject('inconsistent')
        # Suppress adjustments below half of one 5.7 m / 256 range bin.
        if abs(np.median(errors)) < .5*5.7/256:
            return "within_bin"
        proposal = self.shift+normal*np.clip(.35*np.median(errors),-.005,.005)
        if np.linalg.norm(proposal) > .15:
            return self.reject('limit')
        self.shift = proposal
        return 'updated'
