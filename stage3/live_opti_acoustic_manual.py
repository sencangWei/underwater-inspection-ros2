"""Manual driving (and optional auto handover) for the live clear-water chain.

The web bridge writes ``/manual/command`` = ``[monotonic_s, forward, right,
down, yaw]``.  Targets are local NED positions relative to the pilot anchor,
bounded so a hand-driven demo cannot leave the inspected area.  When
``/manual/auto`` exists the reference delegates to ``live_opti_acoustic_nav_route``
(Nav2 path with the certified 3-D depth profile), giving manual -> auto handover.
"""
import json
import math
import os
import time
from pathlib import Path

import numpy as np

BUS = Path('/manual')
TASK_SECONDS = float(os.environ.get('STAGE3_MANUAL_SECONDS', '600'))
# The frozen-pilot patch embeds this integer into source, so keep it an int.
RECOVERY_DEADLINE_S = int(TASK_SECONDS) + 20
# Local-NED target offsets from the anchor.  The hard limits remain the pilot's
# 8 m radial corridor, the -1.2..+3.0 m depth gate and the 7 m radial brake;
# the box only has to cover that corridor so manual inspection can drive the
# whole survey area (pillars, crate, pipeline, panel).
LO = np.array([-1.0, -3.5, -1.2])
HI = np.array([7.5, 3.5, 3.0])

_node = None
_target = None
_last_tick = 0
_active = False
_last_write = 0.0
_auto = False
_wait_hold = None
_nav = None
_axes = [0, 0, 0, 0]
_hold_since = None
_progress = None
_hold_status = 'idle'
_anchor = None
_last_depth = None
# Manual center-return position lock (same pilot position gains, no integral).
HOLD_KP = 45.0
HOLD_KD = 40.0
HOLD_DEADBAND_M = 0.12
MANUAL_FORCE_LIMIT_N = 8.0
HOLD_MIN_FORCE_N = 8.0
HOLD_MAX_FORCE_N = 35.0


def advance(target, pose, axes, dt, released):
    if released:
        return pose.copy()
    f, r, d, turn = axes
    c, s = math.cos(pose[3]), math.sin(pose[3])
    delta = np.array([.10*(c*f-s*r), .10*(s*f+c*r), .07*d, .20*turn])
    q = target + delta * dt
    q[3] = pose[3] + (q[3]-pose[3]+math.pi) % (2*math.pi) - math.pi
    return pose + np.clip(q-pose, -.12, .12)


def within_corridor(anchor, pose):
    # Depth gate uses the pressure depth, never the drifting SVIn2 z estimate;
    # fall back to the last valid pressure depth if a sample is briefly missing.
    depth = None
    if _node is not None and getattr(_node, 'pressure', None):
        depth = float(_node.pressure[1])
    elif _last_depth is not None:
        depth = float(_last_depth)
    else:
        depth = float(pose[2])
    dx, dy = pose[0] - anchor[0], pose[1] - anchor[1]
    down = depth - anchor[2]
    return bool(math.hypot(dx, dy) <= 8.0 and -1.2 <= down <= 3.0)


def manual_correction(bus, release, now, vel, progress):
    """No open-loop return on drifting odometry. Disarm if a push makes no progress."""
    neutral = (0., 0.)
    if release is None or progress == 'stopped':
        return neutral, progress, 'idle' if release is None else 'stopped'
    try:
        token, stamp, x, y, count = json.loads((bus / 'hold_delta').read_text())
        dist = math.hypot(x, y)
        valid = (token == release and release <= stamp and 0 <= now-stamp <= 250_000_000
                 and count >= 12 and dist <= .6)
    except (OSError, TypeError, ValueError):
        valid = False
    if not valid:
        return neutral, progress, 'unobserved'
    # Dissipate release momentum before judging whether position error is shrinking.
    if now-release < 1_000_000_000:
        vx, vy = map(float, vel[:2])
        speed = math.hypot(vx, vy)
        if .025 < speed < 1.:
            gain = min(HOLD_KD, MANUAL_FORCE_LIMIT_N/speed)
            return (-gain*vx, -gain*vy), None, 'braking'
    if dist <= HOLD_DEADBAND_M:
        return neutral, None, 'inside'
    ux, uy = x/dist, y/dist
    along = ux*float(vel[0]) + uy*float(vel[1])
    # Use the first observation after outward motion stops as the baseline.
    # A faulty velocity must never defer the watchdog indefinitely.
    if progress is None:
        if along >= -.005 or now-release >= 5_000_000_000:
            progress = (now, dist)
    elif now-progress[0] >= 2_000_000_000:
        if dist > progress[1] - .01:
            return neutral, 'stopped', 'stopped'
        progress = (now, dist)
    mag = min(MANUAL_FORCE_LIMIT_N, max(0., HOLD_KP*dist - HOLD_KD*along))
    return (ux*mag, uy*mag), progress, 'correcting'


def configure(node):
    global _node, _nav, _target, _last_tick, _active, _last_write, _auto, _hold_since, _last_depth, _wait_hold
    if _node is not None:
        return
    _wait_hold = None
    _node = node
    _last_depth = None
    _target = None
    _last_tick = 0
    _active = False
    _last_write = 0.0
    _auto = False
    _hold_since = None
    if os.environ.get('STAGE3_LIVE_NAV_REPLAN') == '1':
        try:
            import live_opti_acoustic_nav_route as nav_route
            if hasattr(nav_route, 'configure'):
                nav_route.configure(node)
                _nav = nav_route
        except Exception as exc:  # pragma: no cover - diagnostic only
            print('manual: nav route unavailable:', exc, flush=True)
    # Manual XY uses raw SVIn2 pose (not the map-feedback corrected pose in the
    # manual phase): the map->odom correction (~0.1-0.36 m while hovering) is a
    # constant pose bias that would otherwise be chased by the controller.
    raw_admitted = getattr(node, 'raw_admitted', None)
    if raw_admitted is not None:
        previous_admitted = node.admitted

        def manual_admitted():
            if not _auto:
                return raw_admitted()
            return previous_admitted()

        node.admitted = manual_admitted
    # Manual XY uses body thrust on stick input and a fixed stereo keyframe at release.
    # Auto follows the pilot without accumulated XY lookahead error,
    # except during a latched goal/hold where the original XY lock is
    # used (a few-newton creep is invisible to ZUPT and runs away while the
    # estimate stays put).
    if hasattr(node, 'position') and hasattr(node.position, 'compute_control'):
        original = node.position.compute_control

        def hold_force(pose, vel, hold_xy, tau, info):
            tau = np.array(tau, dtype=float, copy=True)
            ex, ey = float(hold_xy[0] - pose[0]), float(hold_xy[1] - pose[1])
            dist = math.hypot(ex, ey)
            if dist <= HOLD_DEADBAND_M:
                tau[0] = tau[1] = 0.
                return tau, info
            yaw = float(pose[5])
            c, s = math.cos(yaw), math.sin(yaw)
            ux, uy = (c * ex + s * ey) / dist, (-s * ex + c * ey) / dist
            v_along = ux * float(vel[0]) + uy * float(vel[1])
            mag = float(np.clip(HOLD_KP * dist - HOLD_KD * v_along,
                                HOLD_MIN_FORCE_N, HOLD_MAX_FORCE_N))
            tau[0] = ux * mag
            tau[1] = uy * mag
            return tau, info

        def auto_hold(target, pose, vel, tau, info):
            if _wait_hold is not None:
                return hold_force(pose, vel, _wait_hold, tau, info)
            hold = None
            if _nav is not None:
                hold = getattr(_nav, 'GOAL_HOLD_LOCAL', None)
                if hold is None:
                    hold = getattr(_nav, 'HOLD_LOCAL', None)
            if hold is None:
                return tau, info
            return hold_force(pose, vel, hold, tau, info)

        def manual_control(target, pose, vel, dt):
            global _progress, _hold_status
            # A moving lookahead creates a persistent XY error. Carrying its
            # integral into turns and the final approach drives overshoot.
            if _auto:
                node.position.integral[:2] = 0.
            tau, info = original(target, pose, vel, dt)
            # FLS proximity guard keeps authority over both stick thrust and
            # hold locks: when it is backing off, use the guard's command.
            if getattr(node, 'fls_safety_active', False):
                return tau, info
            if _auto:
                return auto_hold(target, pose, vel, tau, info)
            node.position.integral[:] = 0.
            tau = np.array(tau, dtype=float, copy=True)
            f, r, d, turn = _axes
            if f or r or turn:
                try:
                    speed = float((BUS / 'speed').read_text())
                except (OSError, ValueError):
                    speed = 8.0
                speed = min(20., max(.2, speed))
                tau[0] = 1.35 * speed * f
                tau[1] = 1.15 * speed * r
                tau[5] = 0.16 * speed * turn
                # Only the pilot's 8 m safety corridor is a hard limit for manual
                # flight. Brake radially near 7.0 m instead of clipping a small
                # anchor box, so the operator can drive freely between pillars.
                yaw = float(pose[5])
                c, s = math.cos(yaw), math.sin(yaw)
                wx = c * tau[0] - s * tau[1]
                wy = s * tau[0] + c * tau[1]
                if _anchor is not None:
                    ax = float(pose[0]) - float(_anchor[0])
                    ay = float(pose[1]) - float(_anchor[1])
                    r = math.hypot(ax, ay)
                    if r > 1e-6:
                        ux, uy = ax / r, ay / r
                        vx, vy = float(vel[0]), float(vel[1])
                        vwx = c * vx - s * vy
                        vwy = s * vx + c * vy
                        r_lim = 7.0
                        if r >= r_lim - 0.3:
                            w_rad = wx * ux + wy * uy
                            v_rad = vwx * ux + vwy * uy
                            brake = min(18.0, 45.0 * max(0.0, v_rad)
                                        + 30.0 * max(0.0, r - (r_lim - 0.3)))
                            if w_rad > -brake:
                                delta = w_rad + brake
                                wx -= delta * ux
                                wy -= delta * uy
                tau[0] = c * wx + s * wy
                tau[1] = -s * wx + c * wy
                return tau, info
            tau[5] = 0.
            tau[:2], _progress, _hold_status = manual_correction(
                BUS, _hold_since, node.tick, vel, _progress)
            return tau, info

        node.position.compute_control = manual_control


def _web_plan_wait():
    try:
        x, y = json.loads((BUS / 'goal').read_text())
        goal = (float(x), float(y))
    except FileNotFoundError:
        goal = None  # Use the configured blind goal.
    except (OSError, ValueError, TypeError):
        return 'goal'
    # Nav2 snaps endpoints to 6 cm cell centres (half diagonal < 5 cm).
    if goal is not None and (not _nav.PLAN_STAGE or not math.dist(_nav.PLAN_STAGE[-1], goal) <= .05):
        return 'goal'
    if _nav.GOAL_HOLD_LOCAL is not None:
        return None
    if _nav.NO_PATH:
        return 'path'
    # The replanner emits zero Z (decoded as None) on uncertified 2-D fallback.
    if not _nav.PLAN_Z_STAGE:
        return 'depth'
    return None


def reference(anchor, elapsed):
    global _progress, _hold_status
    global _wait_hold
    global _target, _last_tick, _active, _last_write, _auto, _axes, _hold_since, _anchor, _last_depth
    node = _node
    if node is None:
        return anchor.copy()
    _anchor = np.asarray(anchor, dtype=float)
    if getattr(node, 'pressure', None):
        _last_depth = float(node.pressure[1])
    if _nav is not None and not _auto and (BUS / 'auto').exists():
        _auto = True
        if hasattr(node, 'report'):
            node.report('manual_auto_handover')
    if _auto and _nav is not None:
        wait = _web_plan_wait()
        if wait:
            if _wait_hold is None:
                sample = node.admitted()
                if sample is None:
                    return anchor.copy()
                state = sample[0]
                depth = _last_depth if _last_depth is not None else state[2]
                _wait_hold = np.array([state[0], state[1], depth, state[5]])
                node.report('manual_plan_wait', reason=wait, target=_wait_hold.tolist())
            out = _wait_hold.copy()
        else:
            if _wait_hold is not None:
                node.report('manual_plan_ready')
                _wait_hold = None
            out = _nav.reference(anchor, elapsed)
        now = time.monotonic()
        if now - _last_write > .10:
            _last_write = now
            sample = node.admitted()
            pose = None
            speed = 0.0
            if sample is not None:
                state, vel, _ = sample
                pose = [float(state[0]), float(state[1]),
                        float(node.pressure[1]) if node.pressure else float(state[2]), float(state[5])]
                speed = float(np.hypot(*vel[:2]))
            data = dict(time=now, pose=pose, target=[float(v) for v in out], axes=[0, 0, 0, 0],
                        blocked=False, speed=speed, vertical=0.0, pitch=0.0, roll=0.0,
                        elapsed=float(elapsed), auto=True, plan_wait=wait)
            try:
                (BUS / 'temp').write_text(json.dumps(data))
                (BUS / 'temp').replace(BUS / 'state')
            except OSError:
                pass
        return out
    if _target is None:
        _target = anchor.copy()
    now = time.monotonic()
    dt = min(.1, max(0., (node.tick - _last_tick) * 1e-9))
    _last_tick = node.tick
    sample = node.admitted()
    if sample is None or node.loss or not node.pressure:
        _active = True
        return _target.copy()
    state, vel, _ = sample
    pose = np.array([state[0], state[1], node.pressure[1], state[5]])
    raw = None
    try:
        raw = json.loads((BUS / 'command').read_bytes())
    except (OSError, ValueError):
        pass
    try:
        depth_age = __import__('pilot').DEPTH_AGE_NS
    except Exception:
        depth_age = 300_000_000
    valid = bool(raw and len(raw) == 5 and 0 <= now - raw[0] < .40
                 and 0 <= node.tick - node.pressure[0] <= depth_age)
    axes = raw[1:] if valid else [0, 0, 0, 0]
    _axes = [float(a) for a in axes]
    moving = any(axes)
    if moving:
        _hold_since = _progress = None
        _hold_status = 'idle'
    elif _hold_since is None:
        _hold_since = int(node.tick)
        _progress = None
    if moving or _active:
        _target = advance(_target, pose, axes, dt, not moving)
        _target[:3] = anchor[:3] + np.clip(_target[:3] - anchor[:3], LO, HI)
    _active = moving
    if now - _last_write > .10:
        _last_write = now
        data = dict(time=now, pose=pose.tolist(), target=_target.tolist(), axes=axes,
                    blocked=False, speed=float(np.hypot(*vel[:2])),
                    vertical=float(getattr(node, 'pressure_velocity', 0.0)),
                    pitch=float(np.degrees(state[4])), roll=float(np.degrees(state[3])),
                    elapsed=float(elapsed), auto=_auto,
                    hold_since_ns=_hold_since, hold_status=_hold_status)
        try:
            (BUS / 'temp').write_text(json.dumps(data))
            (BUS / 'temp').replace(BUS / 'state')
        except OSError:
            pass
    return _target.copy()