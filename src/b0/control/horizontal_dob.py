"""Unarmed planar disturbance observer for the Stage 4 holding diagnostic.

Only horizontal still-water drag is modeled. Current and remaining model errors
appear together in the residual. This slow-yaw approximation neglects Coriolis,
roll/pitch coupling and changes of the added-mass tensor over a sample. It is
not an estimator of current velocity and does not handle vertical buoyancy.
"""

from dataclasses import dataclass
from math import atan2, cos, expm1, hypot, isfinite, sin


NE = tuple[float, float]
ZERO = (0.0, 0.0)
NS = 1_000_000_000


def _finite_pair(x):
    return (isinstance(x, tuple) and len(x) == 2
            and all(type(y) in (int, float) and isfinite(y) for y in x))


def _rotate(x, yaw):
    c, s = cos(yaw), sin(yaw)
    return (c*x[0] - s*x[1], s*x[0] + c*x[1])


@dataclass(frozen=True)
class HorizontalDOBConfig:
    # Axis order is surge/sway in the planar FRD body frame.
    effective_mass_kg: NE
    linear_damping: NE
    quadratic_damping: NE
    filter_tau_s: float
    max_compensation_n: float
    max_age_ns: int
    min_interval_ns: int
    max_interval_ns: int

    def __post_init__(self):
        vectors = (self.effective_mass_kg, self.linear_damping, self.quadratic_damping)
        scales = (self.filter_tau_s, self.max_compensation_n)
        times = (self.max_age_ns, self.min_interval_ns, self.max_interval_ns)
        if not (all(_finite_pair(x) for x in vectors) and min(self.effective_mass_kg) > 0
                and min(*self.linear_damping, *self.quadratic_damping) >= 0
                and all(type(x) in (int, float) and isfinite(x) and x > 0 for x in scales)
                and all(type(x) is int and x > 0 for x in times)
                and self.min_interval_ns <= self.max_interval_ns <= self.max_age_ns):
            raise ValueError('invalid horizontal DOB configuration')


@dataclass(frozen=True)
class HorizontalMotion:
    stamp_ns: int
    epoch: str
    velocity_ne_mps: NE
    yaw_rad: float


@dataclass(frozen=True)
class AppliedThrustInterval:
    start_ns: int
    end_ns: int
    epoch: str
    # Time mean of actual horizontal actuator force, projected to NE at each
    # force sample. Not a requested wrench or the latest PWM at the endpoint.
    mean_force_ne_n: NE


@dataclass(frozen=True)
class DisturbanceObservation:
    status: str
    disturbance_ne_n: NE = ZERO
    cancellation_ne_n: NE = ZERO
    raw_residual_ne_n: NE | None = None


class HorizontalDOB:
    """Compute a bounded NE cancellation candidate, never an actuator command.

    Accept only source-clock data already cleared by the feedback adapter.
    A new interval must span the two accepted velocity samples exactly, in the
    same epoch. Repeat both unchanged between updates or supply ``None`` for a
    stream that has lost validity. The caller must reset on disarm and only
    consider a valid candidate in authorized hold mode, within total limits.
    """

    def __init__(self, config: HorizontalDOBConfig):
        self.config = config
        self.reset()

    def reset(self):
        self._now = None
        self._clear()

    def _clear(self, seed=None):
        self._motion = seed
        self._thrust = None
        self._estimate = ZERO

    def _drag_ne(self, motion):
        v = _rotate(motion.velocity_ne_mps, -motion.yaw_rad)
        # Positive sign on the LHS, so this is minus the passive drag force.
        drag = tuple((d1 + d2*abs(u))*u for u,d1,d2 in
                     zip(v,self.config.linear_damping,self.config.quadratic_damping))
        return _rotate(drag, motion.yaw_rad)

    def observe(self, now_ns: int, motion: HorizontalMotion | None,
                thrust: AppliedThrustInterval | None = None) -> DisturbanceObservation:
        if type(now_ns) is not int or now_ns <= 0 or (self._now is not None and now_ns < self._now):
            self.reset()
            return DisturbanceObservation('clock_invalid')
        self._now = now_ns
        if not (isinstance(motion, HorizontalMotion) and type(motion.stamp_ns) is int
                and motion.stamp_ns > 0 and isinstance(motion.epoch, str) and motion.epoch
                and _finite_pair(motion.velocity_ne_mps)
                and type(motion.yaw_rad) in (int, float) and isfinite(motion.yaw_rad)
                and 0 <= now_ns - motion.stamp_ns <= self.config.max_age_ns):
            self._clear()
            return DisturbanceObservation('motion_unavailable')

        old = self._motion
        if old is None or old.epoch != motion.epoch:
            self._clear(motion)
            return DisturbanceObservation('warming_up' if old is None else 'epoch_changed')

        delta = motion.stamp_ns - old.stamp_ns
        if delta == 0 and old == motion and thrust == self._thrust:
            if self._thrust is None:
                return DisturbanceObservation('warming_up')
            return self._result('unchanged')
        if delta <= 0:
            self._clear()
            return DisturbanceObservation('motion_not_monotonic')
        if not self.config.min_interval_ns <= delta <= self.config.max_interval_ns:
            self._clear(motion)
            return DisturbanceObservation('motion_interval_invalid')
        if not (isinstance(thrust, AppliedThrustInterval) and thrust.epoch == motion.epoch
                and type(thrust.start_ns) is int and type(thrust.end_ns) is int
                and (thrust.start_ns, thrust.end_ns) == (old.stamp_ns, motion.stamp_ns)
                and _finite_pair(thrust.mean_force_ne_n)):
            self._clear(motion)
            return DisturbanceObservation('thrust_unavailable')

        dt = delta/NS
        # Use midpoint orientation on the shortest yaw arc for the inertia
        # tensor, and trapezoidal still-water drag over the same interval.
        yaw_step = motion.yaw_rad - old.yaw_rad
        if not isfinite(yaw_step):
            self._clear(motion)
            return DisturbanceObservation('residual_invalid')
        yaw_mid = old.yaw_rad + 0.5*atan2(sin(yaw_step), cos(yaw_step))
        accel = tuple((b - a)/dt for a,b in zip(old.velocity_ne_mps,motion.velocity_ne_mps))
        inertial = _rotate(tuple(m*a for m,a in zip(self.config.effective_mass_kg,
                                                    _rotate(accel,-yaw_mid))),yaw_mid)
        residual = tuple(ma + (d0 + d1)/2 - force for ma,d0,d1,force in
                         zip(inertial,self._drag_ne(old),self._drag_ne(motion),thrust.mean_force_ne_n))
        norm = hypot(*residual)
        if not isfinite(norm):
            self._clear(motion)
            return DisturbanceObservation('residual_invalid')
        limit = self.config.max_compensation_n
        scale = limit/norm if norm > limit else 1.0
        alpha = -expm1(-dt/self.config.filter_tau_s)
        self._estimate = tuple((1-alpha)*f + alpha*(scale*r) for f,r in zip(self._estimate,residual))
        self._motion, self._thrust = motion, thrust
        return self._result('updated',residual)

    def _result(self, status, raw=None):
        return DisturbanceObservation(status,self._estimate,tuple(-x for x in self._estimate),raw)


__all__ = ["AppliedThrustInterval", "DisturbanceObservation", "HorizontalDOB", "HorizontalDOBConfig", "HorizontalMotion"]
