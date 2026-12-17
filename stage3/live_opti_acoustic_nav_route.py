# live_opti_acoustic_nav_route.py — follow a saved 2-D path (Nav2 probe output) in B0.
"""Convert a stage3_map path_xy JSON into a local_NED reference polyline."""
import json
from math import atan2, cos, hypot, pi, sin
import os

import numpy as np

from live_opti_acoustic_box_loop import (
    BOX_CENTER, BOX_HALF_WIDTH, MAIN_PILLAR, SIDE_PILLAR,
)

PATH_FILE = os.environ['STAGE3_LIVE_NAV_PATH']
SPEED_MPS = float(os.environ.get('STAGE3_LIVE_NAV_SPEED', '0.12'))
DOWN_M = float(os.environ.get('STAGE3_LIVE_NAV_DOWN', '-0.40'))
HOLD_S = 4.0

with open(PATH_FILE) as f:
    _doc = json.load(f)
_stage_xy = _doc.get('path_xy') or []
if len(_stage_xy) < 2:
    raise ValueError('navigation path needs at least two points')
# stage3_map = FLIP(local_ned) for X/Y (Z is flipped too; depth handled separately).
LOCAL_XY = [(float(x), -float(y)) for x, y in _stage_xy]
WAYPOINTS = LOCAL_XY


def _seg_dist(px, py, a, b):
    ax, ay = a; bx, by = b
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return hypot(px - ax, py - ay)
    t = max(0., min(1., ((px - ax) * dx + (py - ay) * dy) / denom))
    return hypot(px - (ax + t * dx), py - (ay + t * dy))


def _path_length(pts):
    return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


START_LOCAL = None  # set on first call from anchor
TASK_SECONDS = 30.0
RECOVERY_DEADLINE_S = 50.0


def reference(anchor, elapsed):
    """Drive from anchor along the saved path at a fixed cruise speed."""
    global START_LOCAL, TASK_SECONDS, RECOVERY_DEADLINE_S
    if START_LOCAL is None:
        START_LOCAL = (float(anchor[0]), float(anchor[1]))
        total = _path_length([START_LOCAL, *WAYPOINTS])
        TASK_SECONDS = max(12.0, total / max(SPEED_MPS, 1e-3) + HOLD_S)
        RECOVERY_DEADLINE_S = int(TASK_SECONDS + 20.)
    z = float(anchor[2]) + DOWN_M
    pts = [START_LOCAL, *WAYPOINTS]
    t = max(0.0, float(elapsed))
    if t >= TASK_SECONDS - HOLD_S:
        x, y = WAYPOINTS[-1]
        yaw = _yaw_toward(pts[-2], pts[-1])
        return np.array([x, y, z, yaw])
    remaining = min(t * SPEED_MPS, _path_length(pts))
    for a, b in zip(pts[:-1], pts[1:]):
        seg = hypot(b[0] - a[0], b[1] - a[1])
        if remaining <= seg or (a, b) == (pts[-2], pts[-1]):
            frac = 0.0 if seg <= 1e-12 else min(1.0, remaining / seg)
            x = a[0] + frac * (b[0] - a[0])
            y = a[1] + frac * (b[1] - a[1])
            return np.array([x, y, z, _yaw_toward(a, b)])
        remaining -= seg
    x, y = pts[-1]
    return np.array([x, y, z, _yaw_toward(pts[-2], pts[-1])])


def _yaw_toward(a, b):
    return atan2(b[1] - a[1], b[0] - a[0])


def within_corridor(anchor, pose):
    dx, dy = pose[:2] - anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    x, y, z = c * dx + s * dy, -s * dx + c * dy, pose[2] - anchor[2]
    box_x, box_y = x - BOX_CENTER[0], y - BOX_CENTER[1]
    clearance = hypot(max(0., abs(box_x) - BOX_HALF_WIDTH), max(0., abs(box_y) - BOX_HALF_WIDTH))
    if (clearance < .45 or hypot(x - MAIN_PILLAR[0], y - MAIN_PILLAR[1]) < 1.20
            or hypot(x - SIDE_PILLAR[0], y - SIDE_PILLAR[1]) < 1.00):
        return False
    pts = [START_LOCAL, *WAYPOINTS] if START_LOCAL is not None else WAYPOINTS
    d = min(_seg_dist(x, y, a, b) for a, b in zip(pts[:-1], pts[1:]))
    return bool(d <= .60 and -.9 <= z <= 1.80)
