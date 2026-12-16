"""Two-depth, corner-centred native observation route for the B0 survey."""

from math import pi, sin

from live_opti_acoustic_box_loop import (
    ENTRY_END_S,
    LOWER_DOWN_M,
    ease,
    entry_reference,
    orbit,
    within_corridor,
)


SETUP_S = 12.
SWEEP_S = 20.
NEAR_HOLD_S = 2.
FAR_HOLD_S = 7.
RAMP_S = 2.5
TRANSFER_S = 12.
TAIL_HOLD_S = 5.
NEAR_DEG = 24.
FAR_DEG = 66.
NEAR_RAD = NEAR_DEG * pi / 180.
FAR_RAD = FAR_DEG * pi / 180.
LEVELS = (('middle', .55), ('lower', LOWER_DOWN_M))
FIRST_PASS_S = ENTRY_END_S + SETUP_S
PASSES = {}
for i, (level, _) in enumerate(LEVELS):
    begin = FIRST_PASS_S + i * (2. * SWEEP_S + TRANSFER_S)
    PASSES[f'{level}_forward'] = (begin, begin + SWEEP_S)
    PASSES[f'{level}_reverse'] = (begin + SWEEP_S, begin + 2. * SWEEP_S)
TASK_SECONDS = PASSES['lower_reverse'][1] + TAIL_HOLD_S
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 55.)
# The edge crossing is inside, not between, these 5 s windows.
CORNER_WINDOWS_S = {'forward': (5., 10.), 'reverse': (10., 15.)}


def _travel(elapsed, duration):
    """Cosine speed ramps at the beginning and end of one arc."""
    if elapsed > duration - RAMP_S:
        return (duration - RAMP_S) - _travel(duration - elapsed, duration)
    if elapsed < RAMP_S:
        return .5 * (elapsed - RAMP_S / pi * sin(pi * elapsed / RAMP_S))
    return elapsed - .5 * RAMP_S


def sweep_angle(elapsed):
    duration = SWEEP_S - NEAR_HOLD_S - FAR_HOLD_S
    t = min(max(float(elapsed) - NEAR_HOLD_S, 0.), duration)
    return NEAR_RAD + (FAR_RAD - NEAR_RAD) * _travel(t, duration) / (duration - RAMP_S)


def reference(anchor, elapsed):
    if elapsed <= ENTRY_END_S:
        return entry_reference(anchor, elapsed)
    if elapsed < FIRST_PASS_S:
        a = ease((elapsed - ENTRY_END_S) / SETUP_S)
        return (1. - a) * entry_reference(anchor, ENTRY_END_S) + a * orbit(anchor, NEAR_RAD, LEVELS[0][1])

    for i, (level, depth) in enumerate(LEVELS):
        start, turn = PASSES[f'{level}_forward']
        _, end = PASSES[f'{level}_reverse']
        if elapsed < turn:
            return orbit(anchor, sweep_angle(elapsed - start), depth)
        if elapsed < end:
            return orbit(anchor, sweep_angle(end - elapsed), depth)
        if i + 1 < len(LEVELS) and elapsed < end + TRANSFER_S:
            a = ease((elapsed - end) / TRANSFER_S)
            return orbit(anchor, NEAR_RAD, (1. - a) * depth + a * LEVELS[i + 1][1])
    return orbit(anchor, NEAR_RAD, LEVELS[-1][1])
