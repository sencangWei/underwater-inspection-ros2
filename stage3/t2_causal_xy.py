"""Horizontal sonar/IMU candidate. Process samples in receipt order; never publish control."""

from bisect import bisect_left, bisect_right
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from t2_acoustic_inertial_shadow import (
    MAX_ACOUSTIC_AGE, MAX_ARCHIVE_ANCHOR_AGE, MAX_IMU_STEP, NS, heading,
)

MAX_PACKET_AGE_NS = 2 * NS
MAX_PAIR_INTERVAL_NS = 2_500_000_000
MAX_PAIR_DISPLACEMENT_M = 2.
MIN_DISJOINT_UPDATES = 2
ACOUSTIC_VARIANCE = .08**2


@dataclass(frozen=True)
class XY:
    tick: int
    position: np.ndarray
    velocity: np.ndarray
    imu_only_position: np.ndarray
    attitude_age: int
    acoustic_age: int | None
    recent_acoustic: bool


class CausalXY:
    """Fuse disjoint completed acoustic displacements with raw IMU propagation.

    Start requires a verified stationary release, not a zero-velocity guess in
    the water. Native SVIn2 supplies only already received attitude. Acoustic
    support changes future velocity, not previously emitted positions.
    """

    def __init__(self, start, report=lambda *args, **kwargs: None):
        self.start = start
        self.report = report
        self.gyro = deque()
        self.attitude = deque()
        self.pending = deque()
        self.ticks, self.positions, self.headings = [], [], []
        self.base_pos = np.zeros(2)
        self.base_vel = np.zeros(2)
        self.position = np.zeros(2)
        self.correction = np.zeros((2, 2))
        # Same scales as the independently validated offline inertial shadow.
        self.normal = np.diag([1 / .06**2, 1 / .02**2])
        self.rhs = np.zeros((2, 2))
        self.prev_acc = None
        self.last_support = 0
        self.last_moving = None
        self.updates = 0
        self.unbridged = False

    def feed_attitude(self, tick, quaternion):
        q = np.asarray(quaternion, dtype=float)
        if (tick <= 0 or q.shape != (4,) or not np.isfinite(q).all()
                or abs(np.linalg.norm(q) - 1.) > 1e-3):
            raise ValueError("invalid native attitude")
        if self.attitude and tick <= self.attitude[-1][0]:
            raise ValueError("native attitude source ticks must advance")
        self.attitude.append((tick, Rotation.from_quat(q)))

    def feed_pair(self, pair):
        if pair.reference < self.start:
            return
        if self.pending and self.pending[-1].available > pair.available:
            raise ValueError("acoustic availability regressed")
        if len(self.pending) == 32:
            raise ValueError("acoustic queue exhausted")
        self.pending.append(pair)

    def _at(self, query, values):
        k = bisect_left(self.ticks, query)
        if k < len(self.ticks) and self.ticks[k] == query:
            return values[k]
        if 0 < k < len(self.ticks):
            j = k - 1
            alpha = (query - self.ticks[j]) / (self.ticks[k] - self.ticks[j])
            return (1 - alpha) * values[j] + alpha * values[k]
        return None

    def _correct_acoustic(self, packet, residual):
        dt = (packet.moving - packet.reference) / NS
        midpoint = ((packet.moving + packet.reference) / 2 - self.start) / NS
        H = np.array([dt, dt * midpoint])
        self.normal += np.outer(H, H) / ACOUSTIC_VARIANCE
        self.rhs += np.outer(H, residual) / ACOUSTIC_VARIANCE
        self.correction = np.linalg.solve(self.normal, self.rhs)

    def _accept_pending(self, tick):
        while self.pending and self.pending[0].available <= tick:
            p = self.pending.popleft()
            if (p.first <= self.last_support or not 0 < p.moving-p.reference <= MAX_PAIR_INTERVAL_NS
                    or tick-p.moving > MAX_PACKET_AGE_NS
                    or np.linalg.norm(p.body_xy) > MAX_PAIR_DISPLACEMENT_M):
                self.report("rejected", source_ns=tick, moving_ns=p.moving, reason="overlap, age or range")
                continue
            base0 = self._at(p.reference, self.positions)
            base1 = self._at(p.moving, self.positions)
            forward = self._at(p.reference, self.headings)
            if base0 is None or base1 is None or forward is None or np.linalg.norm(forward) < .2:
                self.report("rejected", source_ns=tick, moving_ns=p.moving, reason="no causal bracket")
                continue
            forward = forward / np.linalg.norm(forward)
            right = np.array([forward[1], -forward[0]])  # FRD body into native Z-up world.
            acoustic = p.body_xy[0] * forward + p.body_xy[1] * right
            self._correct_acoustic(p, acoustic - (base1 - base0))
            self.last_support = p.last
            self.last_moving = p.moving
            self.updates += 1
            self.report("accepted", source_ns=tick, reference_ns=p.reference, moving_ns=p.moving,
                        available_ns=p.available, acoustic_native_xy=acoustic.tolist(),
                        correction_v0=self.correction[0].tolist(), correction_a=self.correction[1].tolist())

    def feed_imu(self, tick, gyro, accel):
        w, a = np.asarray(gyro, dtype=float), np.asarray(accel, dtype=float)
        if (tick <= 0 or w.shape != (3,) or a.shape != (3,)
                or not np.isfinite(w).all() or not np.isfinite(a).all()):
            raise ValueError("invalid IMU measurement")
        if self.gyro and tick <= self.gyro[-1][0]:
            raise ValueError("IMU source ticks must advance")
        self.gyro.append((tick, w))
        while len(self.gyro) > 1 and self.gyro[1][0] < tick - MAX_ARCHIVE_ANCHOR_AGE:
            self.gyro.popleft()
        while len(self.attitude) > 1 and self.attitude[1][0] < tick - MAX_ARCHIVE_ANCHOR_AGE:
            self.attitude.popleft()
        if tick < self.start or self.unbridged:
            return None
        j = bisect_right([n for n, _ in self.attitude], tick) - 1
        if j < 0:
            return None
        anchor, q = self.attitude[j]
        age = tick - anchor
        if age > MAX_ARCHIVE_ANCHOR_AGE:
            return None
        gyros = list(self.gyro)
        i = bisect_right([n for n, _ in gyros], anchor)
        if i == 0:
            return None
        prev_w = gyros[i - 1][1]
        cursor = anchor
        for nt, next_w in gyros[i:]:
            if nt - cursor > MAX_IMU_STEP:
                return None
            q = q * Rotation.from_rotvec((prev_w + next_w) * ((nt - cursor) / (2 * NS)))
            prev_w, cursor = next_w, nt
        xy_acc = q.apply(a)[:2]
        prev_tick = self.ticks[-1] if self.ticks else self.start
        dt = (tick - prev_tick) / NS
        if not 0 <= tick - prev_tick <= MAX_IMU_STEP:
            self.unbridged = True
            self.report("unbridged", source_ns=tick, previous_ns=prev_tick)
            return None
        if self.prev_acc is not None:
            next_v = self.base_vel + .5 * (self.prev_acc + xy_acc) * dt
            dx = .5 * (self.base_vel + next_v) * dt
            self.base_pos += dx
            self.base_vel = next_v
            elapsed_mid = (tick + prev_tick - 2 * self.start) / (2 * NS)
            self.position += dx + (self.correction[0] + elapsed_mid * self.correction[1]) * dt
        self.prev_acc = xy_acc
        self.ticks.append(tick)
        self.positions.append(self.base_pos.copy())
        self.headings.append(heading(q.as_quat()))
        self._accept_pending(tick)
        acoustic_age = None if self.last_moving is None else tick - self.last_moving
        v = self.base_vel + self.correction[0] + (tick - self.start) / NS * self.correction[1]
        return XY(tick, self.position.copy(), v, self.base_pos.copy(), age, acoustic_age,
                  self.updates >= MIN_DISJOINT_UPDATES and 0 <= acoustic_age <= MAX_ACOUSTIC_AGE)
