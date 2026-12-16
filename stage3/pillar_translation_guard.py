"""B0 experiment only. Limit XY registration updates in stage3_odom metres."""
from collections import deque

import numpy as np


class TranslationGuard:
    def __init__(self):
        self.history = deque(maxlen=3)
        self.shift = np.zeros(2)
        self.last = None

    def update(self, stamp, result):
        if self.last is not None and stamp <= self.last:
            raise ValueError('non-increasing scan stamp')
        if self.last is not None and stamp - self.last > 1_100_000_000:
            self.history.clear()
            self.shift[:] = 0.
        self.last = stamp
        v = np.asarray(result.get('shift_m', []), dtype=float)
        reason = 'unverified'
        target = np.zeros(2)
        if (result.get('reason') == 'candidate' and result.get('rank') == 2
                and v.shape == (2,) and np.isfinite(v).all() and np.linalg.norm(v) <= .08):
            self.history.append(v.copy())
            reason = 'warming'
            if len(self.history) == 3:
                center = np.median(self.history, axis=0)
                length = np.linalg.norm(center)
                if np.linalg.norm(np.asarray(self.history)-center, axis=1).max() >= .01:
                    reason = 'inconsistent'
                elif length < .02:
                    reason = 'deadband'
                else:
                    reason = 'confirmed'
                    target = center * (min(length-.01, .03) / length)
        else:
            self.history.clear()
        delta = target - self.shift
        self.shift += delta * min(1., .005 / max(1e-12, np.linalg.norm(delta)))
        applied = bool(np.linalg.norm(self.shift) > 1e-9)
        return dict(raw=result, gate=reason, reason='candidate' if applied else 'hold',
                    shift_m=self.shift.tolist() if applied else [0., 0.])
