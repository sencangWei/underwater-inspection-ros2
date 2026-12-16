"""Three levels of same-corner B0 revisits for native optical/acoustic recording."""

from math import pi, sin

from live_opti_acoustic_box_loop import (
    ENTRY_END_S, LOWER_DOWN_M, UPPER_DOWN_M, UPPER_START_S,
    ease, entry_reference, orbit, within_corridor,
)


SWEEP_S = 20.
RAMP_S = 3.
TRANSFER_S = 12.
CORNER_ANGLE = 78. * pi / 180.
LEVELS = (('upper', UPPER_DOWN_M), ('middle', .55), ('lower', LOWER_DOWN_M))
PASSES = {}
for i, (level, _) in enumerate(LEVELS):
    begin = UPPER_START_S + i * (2. * SWEEP_S + TRANSFER_S)
    PASSES[f'{level}_forward'] = (begin, begin + SWEEP_S)
    PASSES[f'{level}_reverse'] = (begin + SWEEP_S, begin + 2. * SWEEP_S)
TASK_SECONDS = PASSES['lower_reverse'][1] + 5.
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 55.)


def sweep_angle(elapsed):
    """Angle with a cosine speed ramp at each endpoint and a cruise plateau."""
    t = min(max(float(elapsed), 0.), SWEEP_S)
    if t > SWEEP_S - RAMP_S:
        return CORNER_ANGLE - sweep_angle(SWEEP_S - t)
    if t < RAMP_S:
        travel = .5 * (t - RAMP_S / pi * sin(pi * t / RAMP_S))
    else:
        travel = t - .5 * RAMP_S
    return CORNER_ANGLE * travel / (SWEEP_S - RAMP_S)


def reference(anchor, elapsed):
    if elapsed <= ENTRY_END_S:
        return entry_reference(anchor, elapsed)
    if elapsed < UPPER_START_S:
        a = ease((elapsed - ENTRY_END_S) / (UPPER_START_S - ENTRY_END_S))
        return (1. - a) * entry_reference(anchor, ENTRY_END_S) + a * orbit(anchor, 0., UPPER_DOWN_M)

    for i, (level, depth) in enumerate(LEVELS):
        start, turn = PASSES[f'{level}_forward']
        _, end = PASSES[f'{level}_reverse']
        if elapsed < turn:
            return orbit(anchor, sweep_angle(elapsed - start), depth)
        if elapsed < end:
            # Retrace the same positions with the same inward yaw, not a 180° turn.
            return orbit(anchor, sweep_angle(end - elapsed), depth)
        if i + 1 < len(LEVELS) and elapsed < end + TRANSFER_S:
            a = ease((elapsed - end) / TRANSFER_S)
            return orbit(anchor, 0., (1. - a) * depth + a * LEVELS[i + 1][1])
    return orbit(anchor, 0., LOWER_DOWN_M)
