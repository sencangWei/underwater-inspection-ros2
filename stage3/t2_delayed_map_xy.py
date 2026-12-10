"""Offline map branch for delayed horizontal relative observations."""

from bisect import bisect_left
from dataclasses import replace
from math import expm1

import numpy as np

from t2_causal_xy import ACOUSTIC_VARIANCE, CausalXY, MAX_PACKET_AGE_NS, MAX_PAIR_INTERVAL_NS, NS


HISTORY_NS = MAX_PACKET_AGE_NS + MAX_PAIR_INTERVAL_NS
# Continuous-time densities of the frozen Stonefish 50 Hz sensor model.
ACCEL_DENSITY = .005 * np.sqrt(.02)
TILT_DRIFT_DENSITY = 9.81 * .001 * np.sqrt(.02)
# Offline output shaping only. These are not demonstrated control bounds.
OUTPUT_CORRECTION_MAX_MPS = .20
OUTPUT_CORRECTION_RAMP_S = .5


class DelayedDisplacement:
    """Linear error-state filter with bounded correlated position clones.

    Live state is (position error, velocity error, additive acceleration error).
    The cloned poses are relative to the same IMU-only trajectory. Marginalizing
    old clones drops rows/columns of the posterior covariance, not information
    carried by the remaining states. Both planar axes share noise scales, but
    updates estimate their means independently. This is not a calibrated 6DoF filter.
    """

    def __init__(self, start):
        self.last = start
        self.ticks = []
        self.mean = np.zeros((3, 2))
        self.cov = np.diag([0., .06**2, .02**2])

    def advance(self, tick):
        dt = (tick - self.last) / NS
        if dt < 0 or (self.ticks and dt == 0):
            raise ValueError('map correction samples must advance')
        self.last = tick
        drop = max(0, bisect_left(self.ticks, tick - HISTORY_NS) - 1)
        if drop:
            keep = [0, 1, 2, *range(3 + drop, len(self.mean))]
            self.cov = self.cov[np.ix_(keep, keep)]
            self.mean = self.mean[keep]
            del self.ticks[:drop]
        F = np.array([[1., dt, .5*dt**2], [0., 1., dt], [0., 0., 1.]])
        Qa = np.array([[dt**3/3, dt**2/2, 0.], [dt**2/2, dt, 0.], [0., 0., 0.]])
        Qb = np.array([[dt**5/20, dt**4/8, dt**3/6],
                       [dt**4/8, dt**3/3, dt**2/2], [dt**3/6, dt**2/2, dt]])
        old = self.cov
        n = len(self.mean)
        updated = np.empty((n+1, n+1))
        updated[:n, :n] = old
        updated[:3, :3] = F @ old[:3, :3] @ F.T + ACCEL_DENSITY**2 * Qa + TILT_DRIFT_DENSITY**2 * Qb
        updated[:3, 3:n] = F @ old[:3, 3:]
        updated[3:n, :3] = updated[:3, 3:n].T
        updated[n, :n] = updated[:n, n] = updated[0, :n]
        updated[n, n] = updated[0, 0]
        self.mean[:3] = F @ self.mean[:3]
        self.mean = np.vstack((self.mean, self.mean[0]))
        self.cov = updated
        self.ticks.append(tick)

    def _anchor(self, tick):
        i = bisect_left(self.ticks, tick)
        if i < len(self.ticks) and self.ticks[i] == tick:
            return [(i+3, 1.)]
        if not 0 < i < len(self.ticks):
            raise ValueError('relative factor endpoint is outside the source history')
        fraction = (tick-self.ticks[i-1])/(self.ticks[i]-self.ticks[i-1])
        return [(i+2, 1.-fraction), (i+3, fraction)]

    def observe(self, reference, moving, residual):
        if not reference < moving <= self.last:
            raise ValueError('relative measurement must span two causal anchors')
        H = np.zeros(len(self.mean))
        for i, gain in self._anchor(reference):
            H[i] -= gain
        for i, gain in self._anchor(moving):
            H[i] += gain
        cross = self.cov @ H
        innovation_var = ACOUSTIC_VARIANCE + H @ cross
        innovation = np.asarray(residual) - H @ self.mean
        self.mean += np.outer(cross / innovation_var, innovation)
        self.cov -= np.outer(cross, cross) / innovation_var


class DelayedMapXY(CausalXY):
    """Apply the same admitted pings to the offline corrected trajectory only."""

    def __init__(self, start, report=lambda *args, **kwargs: None):
        super().__init__(start, report)
        self.map_filter = DelayedDisplacement(start)

    def _accept_pending(self, tick):
        self.map_filter.advance(tick)
        super()._accept_pending(tick)

    def _correct_acoustic(self, packet, residual):
        super()._correct_acoustic(packet, residual)
        self.map_filter.observe(packet.reference, packet.moving, residual)

    def feed_imu(self, tick, gyro, accel):
        local = super().feed_imu(tick, gyro, accel)
        if local is None:
            return None
        return replace(local, position=local.imu_only_position + self.map_filter.mean[0],
                       velocity=self.base_vel + self.map_filter.mean[1])


class ContinuousMapXY(DelayedMapXY):
    """Expose a causal, no-jump view of the delayed map state for offline scoring.

    The posterior is unchanged. Only the instantaneous position change made
    when a factor arrives is withheld from the current output, then added
    gradually on subsequent IMU intervals. Keep the original age and validity
    flags. This does not make the view a navigation-grade local odometry.
    """

    def __init__(self, start, report=lambda *args, **kwargs: None):
        super().__init__(start, report)
        self.pending_position = np.zeros(2)
        self.previous_output = None

    def _accept_pending(self, tick):
        dt = (tick-self.map_filter.last)/NS
        magnitude = np.linalg.norm(self.pending_position)
        if magnitude:
            fraction = min(-expm1(-dt/OUTPUT_CORRECTION_RAMP_S), OUTPUT_CORRECTION_MAX_MPS*dt/magnitude)
            self.pending_position *= 1.-fraction
        super()._accept_pending(tick)

    def _correct_acoustic(self, packet, residual):
        propagated_position = self.map_filter.mean[0].copy()
        super()._correct_acoustic(packet, residual)
        self.pending_position += self.map_filter.mean[0] - propagated_position

    def feed_imu(self, tick, gyro, accel):
        mapping = super().feed_imu(tick, gyro, accel)
        if mapping is None:
            return None
        position = mapping.position - self.pending_position
        if self.previous_output is None:
            velocity = mapping.velocity
        else:
            previous_tick, previous_position = self.previous_output
            velocity = (position - previous_position) * NS / (tick-previous_tick)
        self.previous_output = (tick, position.copy())
        return replace(mapping, position=position, velocity=velocity)
