"""Reproducible, world-frame current inputs shared by the runner and tests."""

import math
import random


def _smooth_track(elapsed, interval, initial, limits, seed, channel):
    index, fraction = divmod(elapsed, interval)
    index = int(index)

    def knot(i):
        if i == 0:
            return initial
        return random.Random(f"{seed}:{channel}:{i}").uniform(*limits)

    a, b = knot(index), knot(index + 1)
    blend = (1 - math.cos(math.pi * fraction / interval)) / 2
    return a + (b - a) * blend


def velocity_at(current, elapsed):
    """Return NED velocity in m/s. Bearing is where the water is going."""
    north, east, down = current["ned_mps"]
    if current["profile"] == "sine_y":
        east += current["y_amplitude_mps"] * math.sin(2 * math.pi * elapsed / current["period_s"])
    elif current["profile"] == "varying_horizontal":
        elapsed = max(0.0, elapsed)
        speed, bearing = math.hypot(north, east), math.degrees(math.atan2(east, north))
        if current["variation"] in ("speed", "both"):
            speed = _smooth_track(elapsed, current["speed_knot_s"], speed,
                                  current["speed_bounds_mps"], current["seed"], "speed")
        if current["variation"] in ("bearing", "both"):
            span = current["bearing_half_span_deg"]
            bearing = _smooth_track(elapsed, current["bearing_knot_s"], bearing,
                                    (bearing - span, bearing + span), current["seed"], "bearing")
        north, east = speed * math.cos(math.radians(bearing)), speed * math.sin(math.radians(bearing))
    return north, east, down


def update_period(current):
    """Older profiles use the same 10 Hz schedule unless configured explicitly."""
    return 1.0 / current.get("update_hz", 10.0)
