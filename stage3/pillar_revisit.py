"""Causal XY correction for a local stereo map. No estimator or pilot feedback."""
import numpy as np

from pillar_submap_shadow import PillarShadow, sample


class Revisit:
    """Match each lower scan to nearby upper views and predict the next scan."""
    def __init__(self):
        self.views = []
        self.shift = np.zeros(2)
        self.epoch = None
        self.last = -1
        self.frozen = None

    def feed(self, stamp, epoch, xyz, body, phase):
        if not epoch or stamp <= self.last or self.epoch not in (None, epoch):
            raise ValueError('non-monotonic scan or changed epoch')
        if phase not in ('upper', 'lower') or (self.frozen is not None and phase == 'upper'):
            raise ValueError('unexpected phase')
        xy = np.array(body[:2], dtype=float)
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('invalid scan origin')
        if stamp-self.last > 1_200_000_000:
            self.shift.fill(0.)
        self.last, self.epoch = stamp, epoch
        if phase == 'upper':
            self.views.append((xy, sample(xyz)))
            return dict(applied_m=[0., 0.])
        if self.frozen is None:
            if len(self.views) < 5:
                raise ValueError('incomplete reference')
            self.frozen = stamp-1
        prior = self.shift.copy()
        nearby = sorted(self.views, key=lambda item: np.linalg.norm(item[0]-xy))[:5]
        matcher = PillarShadow()
        matcher.reference = [points for _,points in nearby]
        matcher.feed(self.frozen, epoch, None, 'descent')
        result = matcher.feed(stamp, epoch, xyz, 'lower', initial_xy=prior)
        self.shift = np.array(result.get('shift_m', [0., 0.]))
        return dict(applied_m=prior.tolist(), **result)
