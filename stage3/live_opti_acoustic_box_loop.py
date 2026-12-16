"""Two complete, inward-looking B0 box orbits for the live optical/acoustic run."""

from math import cos, hypot, pi, sin

import numpy as np

# Keep independent references: the isolated pilot binds its globals at startup.
from contour_multiview_reference import reference as entry_reference, within_corridor as entry_corridor


ENTRY_END_S = 31.
UPPER_START_S = 39.
LAP_SECONDS = 70.
RAMP_S = 7.
UPPER_END_S = UPPER_START_S + LAP_SECONDS
LOWER_START_S = UPPER_END_S + 22.
LOWER_END_S = LOWER_START_S + LAP_SECONDS
TASK_SECONDS = LOWER_END_S + 7.
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 20.)

# metres in the nominal B0 spawn-relative NED frame; anchor is estimated.
BOX_CENTER = (2.15, -2.60)
BOX_HALF_WIDTH = .55
MAIN_PILLAR = (3.85, 0.)
SIDE_PILLAR = (6.15, 2.50)
RADIUS_M = 1.65
UPPER_DOWN_M = -.40
LOWER_DOWN_M = 1.50


def in_anchor_frame(anchor, local):
    x, y, z, yaw = local
    c, s = cos(anchor[3]), sin(anchor[3])
    return np.array([anchor[0]+c*x-s*y, anchor[1]+s*x+c*y, anchor[2]+z, anchor[3]+yaw])


def eased_lap_angle(elapsed):
    """Integrate a cosine speed ramp, with constant speed between ramps."""
    t = float(np.clip(elapsed, 0., LAP_SECONDS))
    if t > LAP_SECONDS-RAMP_S:
        return 2*pi-eased_lap_angle(LAP_SECONDS-t)
    if t < RAMP_S:
        travel = .5*(t-RAMP_S/pi*sin(pi*t/RAMP_S))
    else:
        travel = t-.5*RAMP_S
    return 2*pi*travel/(LAP_SECONDS-RAMP_S)


def orbit(anchor, angle, down):
    theta = pi/2+angle
    x = BOX_CENTER[0]+RADIUS_M*cos(theta)
    y = BOX_CENTER[1]+RADIUS_M*sin(theta)
    # Forward stereo and the vertical FLS fan both look at the box.
    return in_anchor_frame(anchor, (x, y, down, theta-pi))


def ease(t):
    return .5-.5*cos(pi*t)


def reference(anchor, elapsed):
    if elapsed <= ENTRY_END_S:
        return entry_reference(anchor, elapsed)
    if elapsed < UPPER_START_S:
        a = ease((elapsed-ENTRY_END_S)/(UPPER_START_S-ENTRY_END_S))
        return (1.-a)*entry_reference(anchor, ENTRY_END_S)+a*orbit(anchor, 0., UPPER_DOWN_M)
    if elapsed < UPPER_END_S:
        return orbit(anchor, eased_lap_angle(elapsed-UPPER_START_S), UPPER_DOWN_M)
    if elapsed < LOWER_START_S:
        a = ease((elapsed-UPPER_END_S)/(LOWER_START_S-UPPER_END_S))
        return orbit(anchor, 2*pi, (1.-a)*UPPER_DOWN_M+a*LOWER_DOWN_M)
    return orbit(anchor, 2*pi+eased_lap_angle(elapsed-LOWER_START_S), LOWER_DOWN_M)


def within_corridor(anchor, pose):
    """Keep the admitted pose in the entry or orbit corridor with hard clearances."""
    dx, dy = pose[:2]-anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    x, y, z = c*dx+s*dy, -s*dx+c*dy, pose[2]-anchor[2]
    box_x, box_y = x-BOX_CENTER[0], y-BOX_CENTER[1]
    radius = hypot(box_x, box_y)
    clearance = hypot(max(0., abs(box_x)-BOX_HALF_WIDTH), max(0., abs(box_y)-BOX_HALF_WIDTH))
    if (clearance < .45 or hypot(x-MAIN_PILLAR[0], y-MAIN_PILLAR[1]) < 1.20
            or hypot(x-SIDE_PILLAR[0], y-SIDE_PILLAR[1]) < 1.00):
        return False
    return bool((1.25 <= radius <= 2.15 and -.9 <= z <= 1.80) or entry_corridor(anchor, pose))
