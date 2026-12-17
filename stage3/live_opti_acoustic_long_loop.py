# live_opti_acoustic_long_loop.py — 30-minute continuous orbit for long-run stability.
from math import atan2, cos, hypot, pi, sin
import os

from live_opti_acoustic_box_loop import (
    BOX_CENTER, BOX_HALF_WIDTH, ENTRY_END_S, LAP_SECONDS, LOWER_DOWN_M, MAIN_PILLAR,
    RADIUS_M, RAMP_S, SIDE_PILLAR, UPPER_DOWN_M, UPPER_START_S, ease,
    entry_reference, in_anchor_frame, orbit, within_corridor as box_within_corridor,
)
FACING = os.environ.get('STAGE3_LONG_LOOP_FACING', 'in')
CENTER = os.environ.get('STAGE3_LONG_LOOP_CENTER', 'box')
_FACING_OFFSET = {'in': pi, 'diag': 3*pi/4, 'tan': pi/2, 'outdiag': pi/4, 'out': 0.}
PILLAR_RADIUS = 1.65
PILLAR_START_ANGLE = atan2(-0.95, 2.15-MAIN_PILLAR[0])


def long_orbit(anchor, angle, down):
    if CENTER == 'pillar':
        phi = PILLAR_START_ANGLE + angle
        x = MAIN_PILLAR[0] + PILLAR_RADIUS*cos(phi)
        y = MAIN_PILLAR[1] + PILLAR_RADIUS*sin(phi)
        return in_anchor_frame(anchor, (x, y, down, phi + pi))
    offset = _FACING_OFFSET.get(FACING)
    if offset is not None and offset != pi:
        theta = pi/2 + angle
        x = BOX_CENTER[0] + RADIUS_M*cos(theta)
        y = BOX_CENTER[1] + RADIUS_M*sin(theta)
        return in_anchor_frame(anchor, (x, y, down, theta - offset))
    return orbit(anchor, angle, down)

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
        return (1. - a) * entry_reference(anchor, ENTRY_END_S) + a * long_orbit(anchor, 0., UPPER_DOWN_M)
    return long_orbit(anchor, long_angle(elapsed - UPPER_START_S), UPPER_DOWN_M)


def within_corridor(anchor, pose):
    if CENTER != 'pillar':
        return box_within_corridor(anchor, pose)
    dx, dy = pose[:2]-anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    x, y, z = c*dx+s*dy, -s*dx+c*dy, pose[2]-anchor[2]
    box_x, box_y = x-BOX_CENTER[0], y-BOX_CENTER[1]
    clearance = hypot(max(0., abs(box_x)-BOX_HALF_WIDTH), max(0., abs(box_y)-BOX_HALF_WIDTH))
    if (clearance < .45 or hypot(x-SIDE_PILLAR[0], y-SIDE_PILLAR[1]) < 1.00
            or hypot(x-MAIN_PILLAR[0], y-MAIN_PILLAR[1]) < 1.20):
        return False
    radius = hypot(x-MAIN_PILLAR[0], y-MAIN_PILLAR[1])
    return bool((1.35 <= radius <= 1.90 and -.9 <= z <= 1.80) or box_within_corridor(anchor, pose))
