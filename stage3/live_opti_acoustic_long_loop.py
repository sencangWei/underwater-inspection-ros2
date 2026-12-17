# live_opti_acoustic_long_loop.py — 30-minute continuous box orbit for long-run stability.
from math import cos, pi, sin
import os

from live_opti_acoustic_box_loop import (
    ENTRY_END_S, LAP_SECONDS, LOWER_DOWN_M, RAMP_S, UPPER_DOWN_M, UPPER_START_S,
    ease, entry_reference, orbit, within_corridor as box_within_corridor,
)

TASK_SECONDS = float(os.environ.get('STAGE3_LONG_LOOP_SECONDS', '1800'))
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 20.)


def long_angle(t):
    t = max(0.0, float(t))
    if t < RAMP_S:
        travel = .5 * (t - RAMP_S / pi * sin(pi * t / RAMP_S))
    else:
        travel = t - .5 * RAMP_S
    return 2 * pi * travel / (LAP_SECONDS - RAMP_S)


def reference(anchor, elapsed):
    if elapsed <= ENTRY_END_S:
        return entry_reference(anchor, elapsed)
    if elapsed < UPPER_START_S:
        a = ease((elapsed - ENTRY_END_S) / (UPPER_START_S - ENTRY_END_S))
        return (1. - a) * entry_reference(anchor, ENTRY_END_S) + a * orbit(anchor, 0., UPPER_DOWN_M)
    return orbit(anchor, long_angle(elapsed - UPPER_START_S), UPPER_DOWN_M)


def within_corridor(anchor, pose):
    return box_within_corridor(anchor, pose)
