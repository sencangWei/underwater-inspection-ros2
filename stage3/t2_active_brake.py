"""Bounded T2 simulation-only horizontal velocity damping after a sonar veto."""

from collections.abc import Mapping
from dataclasses import dataclass
from math import hypot, isfinite


BRAKE_TAIL_NS = 3_000_000_000
BRAKE_MAX_AGE_NS = 250_000_000  # Same source-age bound as the Stage 2 router.
BRAKE_GAIN_NS_M = 60.0  # Trial damping for the measured ~62–70 kg effective horizontal mass.
BRAKE_FORCE_LIMIT_N = 15.0  # Vector cap, below the existing controller's 55 N horizontal budget.
BRAKE_SPEED_DEADBAND_MPS = .04


@dataclass(frozen=True)
class BrakeCommand:
    fx_n: float
    fy_n: float
    reason: str
    finished: bool = False


def _has_admitted_horizontal_twist(status, stamp_ns):
    if not isinstance(status, Mapping):
        return False
    axes = status.get('twist_valid_axes')
    return (status.get('source_ns') == stamp_ns
            and status.get('feedback_source') == 'svin2'
            and status.get('truth_comparison') is False
            and status.get('time_status') == 'valid'
            and status.get('horizontal_valid') is True
            and status.get('frame_id') == 'local_ned'
            and status.get('child_frame_id') == 'bluerov2/base_link'
            and isinstance(axes, (tuple, list))
            and all(i in {v for v in axes if type(v) is int} for i in (0, 1)))


class ActiveBrake:
    """One bounded source-clock tail. Supplied velocity must be BODY FRD x/y."""

    def __init__(self, start_ns):
        if type(start_ns) is not int or start_ns <= 0:
            raise ValueError('brake needs a positive source-clock start')
        self._deadline_ns = start_ns + BRAKE_TAIL_NS
        self._last_ns = start_ns
        self._terminal_reason = None

    def command(self, now_ns, *, stamp_ns=None, velocity_body_xy=None, status=None):
        if self._terminal_reason is None:
            if type(now_ns) is not int or now_ns < self._last_ns:
                self._terminal_reason = 'invalid_source_clock'
            elif now_ns >= self._deadline_ns:
                self._terminal_reason = 'deadline'
        if self._terminal_reason is not None:
            return BrakeCommand(0., 0., self._terminal_reason, finished=True)

        self._last_ns = now_ns
        if (type(stamp_ns) is not int or stamp_ns <= 0 or velocity_body_xy is None
                or not _has_admitted_horizontal_twist(status, stamp_ns)):
            return BrakeCommand(0., 0., 'unadmitted_horizontal_velocity')
        if not 0 <= now_ns - stamp_ns <= BRAKE_MAX_AGE_NS:
            return BrakeCommand(0., 0., 'stale_or_future_horizontal_velocity')
        try:
            vx, vy = map(float, velocity_body_xy)
        except (TypeError, ValueError, OverflowError):
            return BrakeCommand(0., 0., 'invalid_horizontal_velocity')
        speed = hypot(vx, vy)
        if not isfinite(speed):
            return BrakeCommand(0., 0., 'invalid_horizontal_velocity')
        if speed <= BRAKE_SPEED_DEADBAND_MPS:
            return BrakeCommand(0., 0., 'below_speed_deadband')
        magnitude = min(BRAKE_FORCE_LIMIT_N, BRAKE_GAIN_NS_M * (speed - BRAKE_SPEED_DEADBAND_MPS))
        return BrakeCommand(-magnitude * (vx / speed), -magnitude * (vy / speed), 'active_damping')
