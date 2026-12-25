"""Offline v19 §6.4 approach-speed bound for one surveyed motion direction."""

from math import hypot, isfinite, sqrt


def _finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return isfinite(value)
    except OverflowError:
        return False


def approach_speed_limit(
    *,
    hull_clearance_m: float | None,
    covered: bool,
    measurement_stamp_ns: int,
    now_ns: int,
    max_measurement_age_ns: int,
    safety_margin_m: float,
    min_net_decel_mps2: float | None,
    response_delay_s: float | None,
    speed_nonincreasing_during_delay: bool,
    planner_limit_mps: float | None = None,
) -> float:
    """Return a nonnegative automatic speed cap, never a velocity command.

    The caller supplies conservative hull-to-obstacle clearance and validated
    net deceleration for the same actual motion direction and condition. The
    source stamp and current time must use the same clock. Response delay must
    bound measurement update, processing, transport and actuator response.
    If speed may increase during that delay, this model gives no permission;
    the caller must establish a separate worst-case response envelope.
    """
    if covered is not True or speed_nonincreasing_during_delay is not True:
        return 0.
    times = (measurement_stamp_ns, now_ns, max_measurement_age_ns)
    if (not all(type(t) is int and t > 0 for t in times)
            or not 0 <= now_ns - measurement_stamp_ns <= max_measurement_age_ns):
        return 0.
    envelope = (hull_clearance_m, safety_margin_m, min_net_decel_mps2, response_delay_s)
    if not all(_finite_number(value) for value in envelope):
        return 0.
    if (safety_margin_m < 0 or hull_clearance_m <= safety_margin_m
            or min_net_decel_mps2 <= 0 or response_delay_s < 0):
        return 0.
    if planner_limit_mps is not None and (
            not _finite_number(planner_limit_mps) or planner_limit_mps < 0):
        return 0.

    # Solve v*t + v²/(2*a) = d-m. Rationalize hypot(x, y) - x to avoid
    # cancellation for short clearance or long delay. Use ratios to avoid
    # squaring y or summing two potentially large quantities in the denominator.
    x = float(min_net_decel_mps2) * response_delay_s
    y = (sqrt(min_net_decel_mps2) * sqrt(hull_clearance_m - safety_margin_m)) * sqrt(2.)
    norm = hypot(x, y)
    if not isfinite(norm) or norm <= 0:
        return 0.
    speed = y * (y / norm) / (1. + x / norm)
    return speed if planner_limit_mps is None else min(speed, float(planner_limit_mps))


__all__ = ["approach_speed_limit"]
