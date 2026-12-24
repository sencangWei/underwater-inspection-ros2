# live_opti_acoustic_wide_survey.py — wide-area multi-target survey loop for B0.
import math
import os
from math import atan2, cos, sin

import numpy as np

from live_opti_acoustic_box_loop import (
    BOX_CENTER, BOX_HALF_WIDTH, MAIN_PILLAR, SIDE_PILLAR, in_anchor_frame,
)

WAYPOINTS_LOCAL = [
    (0.0, 0.0),
    (0.8, -3.8),
    (4.2, -4.4),
    (5.6, -1.6),
    (6.2, 0.8),
    (8.8, 0.6),
    (8.0, -2.0),
    (5.0, -2.8),
    (2.15, -4.2),
    (0.6, -3.6),
    (0.0, 0.0),
]
if os.environ.get('STAGE3_WIDE_LANES') == '1':
    WAYPOINTS_LOCAL = [
        (0.0, 0.0),
        (-0.3, -4.7),
        (7.8, -4.7),
        (7.8, -4.1),
        (-0.3, -4.1),
        (-0.3, 1.5),
        (4.0, 1.5),
    ]
if os.environ.get('STAGE3_WIDE_EXPAND') == '1':
    WAYPOINTS_LOCAL = [
        (0.0, 0.0),
        (0.0, -4.8),
        (4.4, -5.4),
        (6.8, -2.2),
        (7.4, 0.6),
        (9.2, 1.2),
        (9.0, -2.4),
        (5.2, -3.8),
        (2.15, -5.0),
        (0.0, -4.2),
        (0.0, 0.0),
    ]
if os.environ.get('STAGE3_WIDE_DENSE') == '1':
    center = (3.85, -1.0)
    inset = 0.50
    inner = []
    for x, y in WAYPOINTS_LOCAL:
        d = math.hypot(center[0] - x, center[1] - y)
        if d > 1e-9:
            inner.append((x + inset * (center[0] - x) / d, y + inset * (center[1] - y) / d))
    WAYPOINTS_LOCAL = WAYPOINTS_LOCAL + inner[1:] + [(0.0, 0.0)]
SECOND_BRANCH_WAYPOINTS = [
    (0.0, 0.0),
    (1.0, 0.0),
    (1.5, 0.85),
    (2.2, 1.45),
    (3.4, 1.65),
    (4.6, 1.60),
    (5.6, 1.25),
    (6.4, 0.50),
    (7.0, -0.1),
    (7.45, -0.27),
    (6.5, -0.75),
    (5.4, -1.30),
    (4.3, -1.65),
    (3.6, -1.68),
    (2.8, -1.45),
    (2.0, -1.00),
    (1.2, -0.10),
    (0.0, 0.0),
]

if os.environ.get('STAGE3_WIDE_SECOND_BRANCH') == '1':
    WAYPOINTS_LOCAL = SECOND_BRANCH_WAYPOINTS
FULL_SCAN_WAYPOINTS = [
    (0.0, 0.0),
    (1.6, 0.90),
    (2.8, 1.40),
    (4.0, 1.65),
    (5.2, 1.45),
    (5.9, 0.95),
    (6.5, 0.25),
    (7.0, -0.10),
]

if os.environ.get('STAGE3_WIDE_FULL_SCAN') == '1':
    WAYPOINTS_LOCAL = FULL_SCAN_WAYPOINTS

# Blind-goal 0.55 m certified path vertices (NED local): station scans with a
# depth sweep cover the same corridor the blind planner must certify. The first
# leg detours to (0.40, -2.20) and looks back at the start so the start pose's
# sensor blind spot is observed too.
CORRIDOR_WAYPOINTS = [
    (0.0, 0.0),
    (0.40, -2.20),
    (0.0, 0.0),
    (0.15, -3.54),
    (0.39, -4.02),
    (0.87, -4.44),
    (1.29, -4.56),
    (3.15, -4.56),
    (3.63, -4.32),
    (3.99, -3.90),
    (6.99, -0.18),
    (7.0, -0.20),
]
if os.environ.get('STAGE3_WIDE_BLIND_CORRIDOR') == '1':
    WAYPOINTS_LOCAL = CORRIDOR_WAYPOINTS


SPEED_MPS = float(os.environ.get('STAGE3_WIDE_SPEED', '0.14'))
DOWN_M = float(os.environ.get('STAGE3_WIDE_DOWN', '-0.40'))
MULTIDEPTH = os.environ.get('STAGE3_WIDE_MULTIDEPTH') == '1'
MULTIANGLE = os.environ.get('STAGE3_WIDE_MULTIANGLE') == '1'
SEGMENTED = os.environ.get('STAGE3_WIDE_SEGMENTED') == '1'
FULL_SCAN = os.environ.get('STAGE3_WIDE_FULL_SCAN') == '1'
CORRIDOR = os.environ.get('STAGE3_WIDE_BLIND_CORRIDOR') == '1'
DWELL_S = float(os.environ.get('STAGE3_WIDE_DWELL', '40.0' if FULL_SCAN else '7.0'))
YAW_SWEEP = float(os.environ.get('STAGE3_WIDE_YAW_SWEEP', '0.25'))
DEPTH_SWEEP = float(os.environ.get('STAGE3_WIDE_DEPTH_SWEEP', '0.5'))
PANEL = (10.65, 0.0)
LOOK_TARGET = (3.85, -1.0)  # keep textured concrete cluster/pillars in view
if os.environ.get('STAGE3_WIDE_SECOND_BRANCH') == '1':
    LOOK_TARGET = (6.15, 2.5)  # side pillar as the distant textured target on the south branch
HOLD_S = 4.0


def _seg_lengths():
    pts = WAYPOINTS_LOCAL
    return [math.dist(a, b) for a, b in zip(pts[:-1], pts[1:])]


_LENGTHS = _seg_lengths()
_TOTAL = sum(_LENGTHS)
_env_sec = float(os.environ.get('STAGE3_WIDE_SECONDS', '0'))
def _build_schedule():
    if not (SEGMENTED or FULL_SCAN or CORRIDOR):
        return None, 0.0
    events = []
    t = 0.0
    n = len(WAYPOINTS_LOCAL)
    for i in range(n - 1):
        dur = _LENGTHS[i] / max(SPEED_MPS, 1e-3)
        events.append((t, t + dur, 'travel', i))
        t += dur
        if i < n - 2:
            events.append((t, t + DWELL_S, 'dwell', i + 1))
            t += DWELL_S
    return events, t


_SCHEDULE, _SCHED_TIME = _build_schedule()
TASK_SECONDS = _env_sec if _env_sec > 0 else (_SCHED_TIME + HOLD_S if (SEGMENTED or FULL_SCAN or CORRIDOR) else max(30.0, _TOTAL / max(SPEED_MPS, 1e-3) + HOLD_S))
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 20.)


def _seg_dist(px, py, a, b):
    ax, ay = a; bx, by = b
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    if den <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0., min(1., ((px - ax) * dx + (py - ay) * dy) / den))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _segmented_reference(anchor, elapsed):
    pts = WAYPOINTS_LOCAL
    t = max(0.0, min(float(elapsed), _SCHED_TIME))
    ev = _SCHEDULE[-1]
    for item in _SCHEDULE:
        if item[0] <= t <= item[1]:
            ev = item
            break
    if ev[2] == 'travel':
        i = ev[3]
        a, b = pts[i], pts[i + 1]
        frac = (t - ev[0]) / max(1e-9, ev[1] - ev[0])
        x = a[0] + frac * (b[0] - a[0])
        y = a[1] + frac * (b[1] - a[1])
        down = DOWN_M
        if CORRIDOR:
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        else:
            yaw = math.atan2(LOOK_TARGET[1] - y, LOOK_TARGET[0] - x)
    else:
        idx = ev[3]
        x, y = pts[idx]
        td = t - ev[0]
        if CORRIDOR:
            # Face along the corridor (towards the next station) so the sonar fan
            # and stereo cover the water the blind path will traverse.
            nxt = pts[min(idx + 1, len(pts) - 1)]
            base_yaw = math.atan2(nxt[1] - y, nxt[0] - x)
        else:
            base_yaw = math.atan2(LOOK_TARGET[1] - y, LOOK_TARGET[0] - x)
        if FULL_SCAN:
            yaw = base_yaw + 2 * math.pi * td / max(1.0, DWELL_S)
            down = DOWN_M
        else:
            yaw = base_yaw + YAW_SWEEP * math.sin(2 * math.pi * td / max(1.0, DWELL_S * 0.5))
            down = DOWN_M + DEPTH_SWEEP * (0.5 - 0.5 * math.cos(2 * math.pi * td / max(1.0, DWELL_S)))
    return in_anchor_frame(anchor, (x, y, down, yaw))


def reference(anchor, elapsed):
    if SEGMENTED or FULL_SCAN or CORRIDOR:
        return _segmented_reference(anchor, elapsed)
    z = float(anchor[2]) + DOWN_M
    s = max(0.0, float(elapsed)) * SPEED_MPS
    pts = WAYPOINTS_LOCAL
    x, y = pts[-1]
    yaw = 0.0
    acc = 0.0
    for idx, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
        seg = _LENGTHS[idx]
        yaw = atan2(b[1] - a[1], b[0] - a[0])
        if s <= acc + seg or idx == len(pts) - 2:
            frac = 0.0 if seg <= 1e-12 else min(1.0, max(0.0, (s - acc) / seg))
            x = a[0] + frac * (b[0] - a[0])
            y = a[1] + frac * (b[1] - a[1])
            break
        acc += seg
    down = DOWN_M
    if MULTIDEPTH:
        down = DOWN_M + 0.25 * (0.5 - 0.5 * math.cos(2 * math.pi * float(elapsed) / 80.0))
    yaw = math.atan2(LOOK_TARGET[1] - y, LOOK_TARGET[0] - x)
    if MULTIANGLE:
        yaw += 0.15 * math.sin(2 * math.pi * float(elapsed) / 55.0)
    return in_anchor_frame(anchor, (x, y, down, yaw))


def within_corridor(anchor, pose):
    dx, dy = pose[:2] - anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    x, y, z = c * dx + s * dy, -s * dx + c * dy, pose[2] - anchor[2]
    box_x, box_y = x - BOX_CENTER[0], y - BOX_CENTER[1]
    clearance = math.hypot(max(0., abs(box_x) - BOX_HALF_WIDTH),
                           max(0., abs(box_y) - BOX_HALF_WIDTH))
    if (clearance < .45 or math.hypot(x - MAIN_PILLAR[0], y - MAIN_PILLAR[1]) < 1.20
            or math.hypot(x - SIDE_PILLAR[0], y - SIDE_PILLAR[1]) < 1.00
            or math.hypot(x - PANEL[0], y - PANEL[1]) < 1.00
            or abs(y - 3.6) < .80):
        return False
    pts = WAYPOINTS_LOCAL
    d = min(_seg_dist(x, y, a, b) for a, b in zip(pts[:-1], pts[1:]))
    # The depth sweep can overshoot ~0.5 m past the shallowest target (DOWN_M).
    z_min = -1.25 if CORRIDOR else -.9
    return bool(d <= 2.00 and z_min <= z <= 1.20)
