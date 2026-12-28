"""Simulation-only goal route. Coordinates on the wire are stage3_odom, not map."""
import json
import math
from pathlib import Path
import os
import time

import numpy as np

TASK_SECONDS = float(os.environ.get('STAGE3_LIVE_NAV_SECONDS', '180'))
RECOVERY_DEADLINE_S = int(TASK_SECONDS) + 20
WAIT_FOR_PLAN = True
NOT_REACHED = 'unknown_goal_not_reached'
GOAL_HOLD_DEADBAND_M = .10
GOAL_HOLD_LOCAL = None
_node = None
_hold = None
_goal = None
_path = None
_last_reason = None
_authorized = False
_goal_tick = 0


def requested_goal(current):
    """Read a stage3_odom XY click as local NED. The runner clears the bus at startup."""
    try:
        x, y = json.loads(Path('/manual/goal').read_bytes())
        if math.hypot(x, y) <= 8.:
            return (float(x), -float(y))
    except (ValueError, OSError, TypeError):
        pass
    return current


def configure(node):
    from nav_msgs.msg import Path
    global _node, _goal
    _node = node
    x, y = map(float, os.environ['STAGE3_UNKNOWN_GOAL'].split())
    _goal = (x, -y)

    def receive(msg):
        global _path
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        _path = None
        if stamp < _goal_tick or msg.header.frame_id != 'stage3_odom' or len(msg.poses) < 2:
            return
        points = [p.pose.position for p in msg.poses]
        xyz = np.array([(p.x, -p.y, -p.z) for p in points])
        if np.isfinite(xyz).all():
            _path = stamp, time.monotonic(), xyz

    node.create_subscription(Path, '/b0/unknown_goal/path', receive, 1)
    original = node.position.compute_control

    def guarded_control(target, pose, vel, dt):
        node.position.integral[:2] = 0.
        tau, info = original(target, pose, vel, dt)
        # Never chase a drifting hold position after a path expires.
        # Depth, attitude and the independent FLS intervention retain authority.
        if not _authorized and not getattr(node, 'fls_safety_active', False):
            tau[:2] = 0.
        return tau, info

    node.position.compute_control = guarded_control


def within_corridor(anchor, pose):
    return (math.dist(pose[:2], anchor[:2]) <= 8.0
            and -1.2 <= pose[2] - anchor[2] <= 3.0)


def reference(anchor, elapsed):
    global GOAL_HOLD_LOCAL, _hold, _last_reason, _authorized
    global _goal, _goal_tick, _path
    _authorized = False
    goal = requested_goal(_goal)
    if goal != _goal:
        _goal, _goal_tick = goal, _node.tick
        _path = GOAL_HOLD_LOCAL = None
        _node.report('unknown_goal_changed', goal_ned=list(goal))
    sample = _node.admitted()
    if sample is None:
        # The pilot may otherwise reuse the last XY command during pair grace.
        _node.last_xy_yaw = (0., 0., 0.)
        GOAL_HOLD_LOCAL = None
        return (_hold if _hold is not None else anchor).copy()
    pose, _, stamp = sample
    now = time.monotonic()
    pressure = _node.pressure
    reason = None
    if not pressure or not 0 <= _node.tick - pressure[0] <= 250_000_000 or now-pressure[2] > .5:
        reason = 'pressure'
    elif not 0 <= _node.tick - stamp <= 250_000_000 or _node.loss:
        reason = 'feedback'
    elif _path is None:
        reason = 'no_certificate'
    elif not 0 <= _node.tick - _path[0] <= 1_500_000_000 or now-_path[1] > .75:
        reason = 'stale_map'
    else:
        # Authorize just the first 10 cm. The planner includes an extra
        # 10 cm clearance for displacement between observation and tracking.
        _, _, path = _path
        a, b = path[:2]
        delta = b-a
        distance = np.linalg.norm(delta)
        step = .10
        if len(path) == 2 and math.dist(b[:2], _goal) >= 1.e-6:
            # A frontier loses authorization within one voxel. Ease off before
            # reaching it, while the approach is still certified.
            step = min(step, .5 * max(0., distance - .10))
        target = a + delta * min(1., step / max(1.e-9, distance))
        if math.dist(a, pose[:3]) > .10:
            reason = 'outside_step'
        elif not within_corridor(anchor, target):
            reason = 'corridor'
    if reason:
        GOAL_HOLD_LOCAL = None
        if _hold is None:
            _hold = np.array([*pose[:2], pressure[1] if pressure else anchor[2], pose[5]])
        if reason != _last_reason:
            _node.report('unknown_goal_wait', reason=reason)
            _last_reason = reason
        return _hold.copy()

    _authorized = True
    _hold = None
    _last_reason = None
    if math.dist(b[:2], _goal) < 1.e-6 and math.dist(pose[:3], b) <= .10:
        if GOAL_HOLD_LOCAL is None:
            GOAL_HOLD_LOCAL = np.array([*b, pose[5]])
            _node.report('goal_arrival_latched', position=list(_goal), depth=float(b[2]))
        return GOAL_HOLD_LOCAL.copy()
    GOAL_HOLD_LOCAL = None
    yaw = math.atan2(delta[1], delta[0]) if np.linalg.norm(delta[:2]) > .01 else pose[5]
    return np.array([*target, yaw])
