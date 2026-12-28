# live_opti_acoustic_nav_route.py — follow / replan a 2-D path in B0 local NED.
import heapq
import json
import math
import os
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

from live_opti_acoustic_box_loop import (
    BOX_CENTER, BOX_HALF_WIDTH, MAIN_PILLAR, SIDE_PILLAR,
)

PATH_FILE = os.environ['STAGE3_LIVE_NAV_PATH']
SPEED_MPS = float(os.environ.get('STAGE3_LIVE_NAV_SPEED', '0.12'))
DOWN_M = float(os.environ.get('STAGE3_LIVE_NAV_DOWN', '-0.40'))
HOLD_S = float(os.environ.get('STAGE3_LIVE_NAV_HOLD_S', '4.0'))
PLANNER_MODE = os.environ.get('STAGE3_LIVE_NAV_PLANNER', 'astar')
REPLAN_ENABLED = os.environ.get('STAGE3_LIVE_NAV_REPLAN') == '1' or PLANNER_MODE == 'nav2'
WAIT_FOR_PLAN = os.environ.get('STAGE3_LIVE_NAV_WAIT_FOR_PLAN') == '1'
BASE_MAP_FILE = os.environ.get('STAGE3_LIVE_NAV_BASE_MAP')
CLEARANCE_M = float(os.environ.get('STAGE3_LIVE_NAV_CLEARANCE', '0.30'))
LOOKAHEAD_M = 0.25
REPLAN_PERIOD_S = 0.25
GOAL_ARRIVAL_M = 0.15
GOAL_HOLD_ENTER_M = 0.10
GOAL_HOLD_EXIT_M = 0.30
GOAL_HOLD_DEADBAND_M = GOAL_HOLD_ENTER_M

with open(PATH_FILE) as f:
    _doc = json.load(f)
_stage_xy = _doc.get('path_xy') or []
if len(_stage_xy) < 2 and not (WAIT_FOR_PLAN and len(_stage_xy) == 1):
    raise ValueError('navigation path needs at least two points (or one blind goal with WAIT_FOR_PLAN)')
PLAN_STAGE = ([(float(x), float(y)) for x, y in _stage_xy]
              if len(_stage_xy) >= 2 else [])
PLAN_Z_STAGE = None
LAST_LOCAL_Z = None
GOALS_STAGE = [(float(x), float(y)) for x, y in (_doc.get('goals') or [])]
GOAL_STAGE = (GOALS_STAGE[0] if GOALS_STAGE
              else (float(_stage_xy[-1][0]), float(_stage_xy[-1][1])))
WAYPOINTS = ([(x, -y) for x, y in PLAN_STAGE] if PLAN_STAGE
             else [(GOAL_STAGE[0], -GOAL_STAGE[1])])   # local NED for initial route

BASE_GRID = BASE_RES = BASE_ORIGIN = None
if BASE_MAP_FILE:
    _b = np.load(BASE_MAP_FILE)
    BASE_GRID = np.asarray(_b['grid'], dtype=np.int8)
    BASE_RES = float(_b['resolution'])
    BASE_ORIGIN = np.asarray(_b['origin'][:2], dtype=float)

NODE = None
CURRENT_STAGE = None
CURRENT_LOCAL = None
HOLD_LOCAL = None
GOAL_HOLD_LOCAL = None
LAST_GOAL_HOLD_RESET_S = None
LIVE_GRID = None
LIVE_WALL = 0.0
NO_PATH = bool(WAIT_FOR_PLAN and len(PLAN_STAGE) < 2)
STOP_REPORTED = False
REPLAN_COUNT = 0
LAST_REPLAN_WALL = 0.0
LAST_PLAN_CHECK = None
START_LOCAL = None
TASK_SECONDS = float(os.environ.get('STAGE3_LIVE_NAV_SECONDS', '0'))
if TASK_SECONDS <= 0:
    _route_pts = GOALS_STAGE if WAIT_FOR_PLAN and GOALS_STAGE else WAYPOINTS
    _route_length = sum(math.dist(a, b) for a, b in zip(
        [(0., 0.), *_route_pts][:-1], [(0., 0.), *_route_pts][1:]))
    if WAIT_FOR_PLAN:
        TASK_SECONDS = max(80.0, 2.0 * _route_length / SPEED_MPS + 30.0
                           + HOLD_S * max(1, len(GOALS_STAGE)))
    else:
        TASK_SECONDS = max(12.0, _route_length / SPEED_MPS + HOLD_S)
RECOVERY_DEADLINE_S = int(TASK_SECONDS + 20.)


def configure(node):
    """Attach live map/path inputs and current pose hook (MAP_FEEDBACK-aware)."""
    global NODE
    NODE = node
    from nav_msgs.msg import Path
    original = node.admitted

    def admitted():
        global CURRENT_STAGE, CURRENT_LOCAL
        sample = original()
        if sample is not None:
            p = sample[0]
            CURRENT_STAGE = (float(p[0]), -float(p[1]))
            CURRENT_LOCAL = ((float(p[0]), float(p[1]), float(p[5]))
                             if len(p) >= 6 else None)
        return sample

    node.admitted = admitted
    if PLANNER_MODE == 'nav2':
        last_sig = {'sig': None}
        def on_path(msg):
            global PLAN_STAGE, PLAN_Z_STAGE, NO_PATH, HOLD_LOCAL, GOAL_STAGE
            global GOAL_HOLD_LOCAL, LAST_GOAL_HOLD_RESET_S
            pts = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
            zs = [float(p.pose.position.z) for p in msg.poses]
            if len(pts) >= 2:
                new_goal = pts[-1]
                if math.dist(new_goal, GOAL_STAGE) > 0.05:
                    GOAL_STAGE = new_goal
                    GOAL_HOLD_LOCAL = None
                    LAST_GOAL_HOLD_RESET_S = None
                    _reset_position_controller()
                has_z = len(zs) == len(pts) and any(abs(z) > 1e-6 for z in zs)
                sig = (len(pts), round(pts[0][0], 3), round(pts[0][1], 3),
                       round(pts[-1][0], 3), round(pts[-1][1], 3),
                       round(pts[len(pts)//2][0], 3), round(pts[len(pts)//2][1], 3),
                       round(min(zs), 3) if has_z else 0.0, round(max(zs), 3) if has_z else 0.0)
                if NO_PATH or sig != last_sig['sig']:
                    last_sig['sig'] = sig
                    PLAN_STAGE = pts
                    PLAN_Z_STAGE = zs if has_z else None
                    NO_PATH = False
                    HOLD_LOCAL = None
                    if NODE is not None:
                        NODE.report('nav_plan_received', points=len(pts),
                                    depth_profile=bool(PLAN_Z_STAGE),
                                    depth_min=round(min(zs), 3) if PLAN_Z_STAGE else None,
                                    depth_max=round(max(zs), 3) if PLAN_Z_STAGE else None,
                                    start=list(pts[0]), goal=list(pts[-1]))
            else:
                if not NO_PATH and NODE is not None:
                    NODE.report('nav_plan_stop', reason='empty_path')
                # Keep the last valid path geometry for hold/corridor checks;
                # NO_PATH alone switches control to the fixed hold pose.
                NO_PATH = True
        node.create_subscription(Path, '/stage3/nav/plan_path', on_path, 10)
        return
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import qos_profile_sensor_data

    def on_grid(msg):
        global LIVE_GRID, LIVE_WALL
        if msg.header.frame_id != 'stage3_map' or not msg.info.width * msg.info.height:
            return
        vals = np.frombuffer(bytes(msg.data), dtype=np.int8).reshape(
            msg.info.height, msg.info.width).copy()
        LIVE_GRID = (msg.info.origin.position.x, msg.info.origin.position.y,
                     float(msg.info.resolution), vals)
        LIVE_WALL = time.monotonic()

    node.create_subscription(OccupancyGrid, '/stage3/map/octomap_grid', on_grid,
                             qos_profile_sensor_data)


def _stage_world_to_cell(x, y):
    ix = int(math.floor((x - BASE_ORIGIN[0]) / BASE_RES))
    iy = int(math.floor((y - BASE_ORIGIN[1]) / BASE_RES))
    return ix, iy


def _cell_to_stage(ix, iy):
    return (float(BASE_ORIGIN[0] + (ix + .5) * BASE_RES),
            float(BASE_ORIGIN[1] + (iy + .5) * BASE_RES))


def _combined_grid():
    g = BASE_GRID.copy()
    if (LIVE_GRID is not None and time.monotonic() - LIVE_WALL <= 2.0):
        ox, oy, r, vals = LIVE_GRID
        ys, xs = np.nonzero(vals >= 50)
        if len(xs):
            wx = ox + (xs + .5) * r
            wy = oy + (ys + .5) * r
            ix = np.floor((wx - BASE_ORIGIN[0]) / BASE_RES).astype(int)
            iy = np.floor((wy - BASE_ORIGIN[1]) / BASE_RES).astype(int)
            ok = ((ix >= 0) & (ix < g.shape[1]) & (iy >= 0) & (iy < g.shape[0]))
            g[iy[ok], ix[ok]] = 100
    return g


def _safe_mask(g):
    free = g == 0
    dist = distance_transform_edt(np.pad(free, 1), sampling=BASE_RES)[1:-1, 1:-1]
    return free & (dist > CLEARANCE_M + math.sqrt(2) * BASE_RES / 2)


def _point_safe(safe, stage_xy):
    ix, iy = _stage_world_to_cell(*stage_xy)
    return 0 <= iy < safe.shape[0] and 0 <= ix < safe.shape[1] and bool(safe[iy, ix])


def _segment_safe(safe, a, b):
    n = max(1, int(math.ceil(math.dist(a, b) / (BASE_RES / 2))))
    return all(_point_safe(safe, (a[0] + (b[0] - a[0]) * k / n,
                                  a[1] + (b[1] - a[1]) * k / n)) for k in range(n + 1))


def _plan_valid(safe, plan):
    if len(plan) < 2:
        return False
    if not all(_point_safe(safe, p) for p in plan):
        return False
    return all(_segment_safe(safe, a, b) for a, b in zip(plan, plan[1:]))


def _astar(safe, start, goal):
    sx, sy = _stage_world_to_cell(*start)
    gx, gy = _stage_world_to_cell(*goal)
    h, w = safe.shape
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    if not safe[sy, sx] or not safe[gy, gx]:
        return None
    dirs = [(-1, 0, 1.), (1, 0, 1.), (0, -1, 1.), (0, 1, 1.),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
    def heur(x, y):
        dx, dy = abs(x - gx), abs(y - gy)
        return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)
    start_n = (sx, sy); goal_n = (gx, gy)
    score = {start_n: 0.0}; parent = {start_n: None}
    pq = [(heur(sx, sy), 0.0, start_n)]; closed = set()
    while pq:
        _, g, u = heapq.heappop(pq)
        if u in closed:
            continue
        closed.add(u)
        if u == goal_n:
            path = []
            while u is not None:
                path.append(_cell_to_stage(*u))
                u = parent[u]
            path.reverse()
            path[-1] = goal
            return path
        ux, uy = u
        for dx, dy, cost in dirs:
            v = (ux + dx, uy + dy)
            if not (0 <= v[0] < w and 0 <= v[1] < h) or not safe[v[1], v[0]]:
                continue
            ng = g + cost * BASE_RES
            if ng < score.get(v, 1e18):
                score[v] = ng; parent[v] = u
                heapq.heappush(pq, (ng + heur(*v), ng, v))
    return None


def _replan_if_needed(elapsed):
    global PLAN_STAGE, NO_PATH, REPLAN_COUNT, LAST_REPLAN_WALL, LAST_PLAN_CHECK
    if not REPLAN_ENABLED or BASE_GRID is None or CURRENT_STAGE is None:
        return
    now = time.monotonic()
    if now - LAST_REPLAN_WALL < REPLAN_PERIOD_S:
        return
    LAST_REPLAN_WALL = now
    g = _combined_grid()
    safe = _safe_mask(g)
    if _plan_valid(safe, PLAN_STAGE) and not NO_PATH:
        return
    # Replan from current pose to fixed goal.
    start = CURRENT_STAGE
    _six, _siy = _stage_world_to_cell(*start)
    if not (0 <= _six < safe.shape[1] and 0 <= _siy < safe.shape[0]):
        return  # still approaching the mapped area; keep initial path
    if not _point_safe(safe, start):
        ys, xs = np.nonzero(safe)
        if not len(xs):
            NO_PATH = True
            return
        wx = BASE_ORIGIN[0] + (xs + .5) * BASE_RES
        wy = BASE_ORIGIN[1] + (ys + .5) * BASE_RES
        d2 = (wx - start[0]) ** 2 + (wy - start[1]) ** 2
        k = int(np.argmin(d2))
        if d2[k] > 0.45 ** 2:
            NO_PATH = True
            if NODE is not None and not STOP_REPORTED:
                NODE.report('nav_replan_stop', reason='current_not_safe', current=list(start))
            globals()['STOP_REPORTED'] = True
            return
        start = (float(wx[k]), float(wy[k]))
    new_plan = _astar(safe, start, GOAL_STAGE)
    if new_plan:
        if math.dist(CURRENT_STAGE, new_plan[0]) > 1e-6:
            new_plan = [CURRENT_STAGE, *new_plan]
        PLAN_STAGE = new_plan
        NO_PATH = False
        globals()['HOLD_LOCAL'] = None
        globals()['STOP_REPORTED'] = False
        REPLAN_COUNT += 1
        if NODE is not None:
            NODE.report('nav_replan', reason='path_blocked', points=len(new_plan),
                        length_m=round(sum(math.dist(a, b) for a, b in zip(new_plan, new_plan[1:])), 3),
                        replan_count=REPLAN_COUNT)
    else:
        NO_PATH = True
        if not STOP_REPORTED and NODE is not None:
            NODE.report('nav_replan_stop', reason='no_safe_path', current=list(CURRENT_STAGE))
        globals()['STOP_REPORTED'] = True


def _z_lerp(idx, frac):
    if not PLAN_Z_STAGE or len(PLAN_Z_STAGE) != len(PLAN_STAGE):
        return None
    i0 = max(0, min(idx, len(PLAN_Z_STAGE) - 1))
    i1 = max(0, min(idx + 1, len(PLAN_Z_STAGE) - 1))
    return PLAN_Z_STAGE[i0] + frac * (PLAN_Z_STAGE[i1] - PLAN_Z_STAGE[i0])


def _lookahead_target(current_stage):
    if NO_PATH or len(PLAN_STAGE) < 2:
        return current_stage, current_stage, None
    best = None
    for i, (a, b) in enumerate(zip(PLAN_STAGE, PLAN_STAGE[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        den = dx * dx + dy * dy
        t = 0.0 if den <= 1e-12 else max(0.0, min(1.0, ((current_stage[0] - a[0]) * dx +
                                                          (current_stage[1] - a[1]) * dy) / den))
        proj = (a[0] + t * dx, a[1] + t * dy)
        d = math.dist(current_stage, proj)
        if best is None or d < best[0]:
            best = (d, i, t)
    if best is None:
        return PLAN_STAGE[0], PLAN_STAGE[0], _z_lerp(0, 0.0)
    if best[0] > 1.2:
        # Rejoin the nearest point on the current path; returning the path
        # start here causes a backward pull / limit cycle once tracking error
        # grows near a detour or the goal.
        _, idx, t = best
        a, b = PLAN_STAGE[idx], PLAN_STAGE[idx + 1]
        proj = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        return PLAN_STAGE[-1], proj, _z_lerp(idx, t)
    _, idx, t = best
    a, b = PLAN_STAGE[idx], PLAN_STAGE[idx + 1]
    seg_len = math.dist(a, b)
    seg_remaining = seg_len * (1 - t)
    need = LOOKAHEAD_M
    if seg_remaining >= need:
        frac = min(1.0, (seg_len * t + need) / max(1e-12, seg_len))
        target = (a[0] + frac * (b[0] - a[0]), a[1] + frac * (b[1] - a[1]))
        return PLAN_STAGE[-1], target, _z_lerp(idx, frac)
    need -= seg_remaining
    for j in range(idx + 1, len(PLAN_STAGE) - 1):
        seg = math.dist(PLAN_STAGE[j], PLAN_STAGE[j + 1])
        if seg >= need:
            frac = need / max(1e-12, seg)
            p, q = PLAN_STAGE[j], PLAN_STAGE[j + 1]
            return PLAN_STAGE[-1], (p[0] + frac * (q[0] - p[0]), p[1] + frac * (q[1] - p[1])), _z_lerp(j, frac)
        need -= seg
    return PLAN_STAGE[-1], PLAN_STAGE[-1], _z_lerp(len(PLAN_STAGE) - 2, 1.0)


def _yaw_toward(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _reset_position_controller():
    """Clear integral windup when entering a stop/goal hold or resuming."""
    if NODE is not None:
        reset = getattr(getattr(NODE, 'position', None), 'reset', None)
        if callable(reset):
            reset()


def reference(anchor, elapsed):
    global START_LOCAL, LAST_LOCAL_Z, HOLD_LOCAL, GOAL_HOLD_LOCAL, LAST_GOAL_HOLD_RESET_S
    z = float(anchor[2]) + DOWN_M
    if WAIT_FOR_PLAN and len(PLAN_STAGE) < 2:
        x, y, yaw = ((CURRENT_LOCAL[0], CURRENT_LOCAL[1], CURRENT_LOCAL[2])
                     if CURRENT_LOCAL is not None
                     else (float(anchor[0]), float(anchor[1]), float(anchor[3])))
        zhold = float(LAST_LOCAL_Z if LAST_LOCAL_Z is not None else z)
        return np.array([x, y, zhold, yaw], dtype=float)
    if REPLAN_ENABLED and CURRENT_STAGE is not None:
        if PLANNER_MODE != 'nav2':
            _replan_if_needed(elapsed)
        cur_l = (CURRENT_STAGE[0], -CURRENT_STAGE[1])
        if GOAL_HOLD_LOCAL is not None:
            if (LAST_GOAL_HOLD_RESET_S is None
                    or elapsed - LAST_GOAL_HOLD_RESET_S >= 2.0):
                _reset_position_controller()
                LAST_GOAL_HOLD_RESET_S = elapsed
            return GOAL_HOLD_LOCAL.copy()
        if NO_PATH:
            if HOLD_LOCAL is None:
                x, y, yaw = ((CURRENT_LOCAL[0], CURRENT_LOCAL[1], CURRENT_LOCAL[2])
                             if CURRENT_LOCAL is not None
                             else (cur_l[0], cur_l[1], float(anchor[3])))
                zhold = float(LAST_LOCAL_Z if LAST_LOCAL_Z is not None else z)
                HOLD_LOCAL = np.array([x, y, zhold, yaw])
                _reset_position_controller()
                if NODE is not None:
                    NODE.report('nav_plan_hold', position=[x, y], depth=round(zhold, 3),
                                yaw=round(float(yaw), 4))
            return HOLD_LOCAL.copy()
        if HOLD_LOCAL is not None:
            HOLD_LOCAL = None
            _reset_position_controller()
        goal_l = (GOAL_STAGE[0], -GOAL_STAGE[1])
        if math.dist(cur_l, goal_l) <= GOAL_ARRIVAL_M:
            z_goal = (-PLAN_Z_STAGE[-1] if PLAN_STAGE and PLAN_Z_STAGE
                      else (LAST_LOCAL_Z if LAST_LOCAL_Z is not None else z))
            home_goal = (len(GOALS_STAGE) > 1
                         and math.dist(GOAL_STAGE, GOALS_STAGE[-1]) <= 0.05)
            yaw_goal = (float(anchor[3]) if home_goal
                        else (CURRENT_LOCAL[2] if CURRENT_LOCAL is not None
                              else float(anchor[3])))
            GOAL_HOLD_LOCAL = np.array([goal_l[0], goal_l[1], float(z_goal), float(yaw_goal)])
            LAST_LOCAL_Z = float(z_goal)
            LAST_GOAL_HOLD_RESET_S = elapsed
            _reset_position_controller()
            if NODE is not None:
                NODE.report('goal_arrival_latched', position=list(goal_l),
                            depth=round(float(z_goal), 3),
                            yaw=round(float(yaw_goal), 4))
            return GOAL_HOLD_LOCAL.copy()
        goal, target, z_stage = _lookahead_target(CURRENT_STAGE)
        tl = (target[0], -target[1])  # local NED x,y
        if math.dist(tl, cur_l) < 0.08:
            tl = (GOAL_STAGE[0], -GOAL_STAGE[1])
            if PLAN_STAGE and PLAN_Z_STAGE:
                z_stage = PLAN_Z_STAGE[-1]
        z_local = -z_stage if z_stage is not None else z
        LAST_LOCAL_Z = float(z_local)
        yaw = _yaw_toward(cur_l, tl) if math.dist(tl, cur_l) > 1e-6 else float(anchor[3])
        return np.array([tl[0], tl[1], float(z_local), yaw])
    if START_LOCAL is None:
        START_LOCAL = (float(anchor[0]), float(anchor[1]))
    pts = [START_LOCAL, *WAYPOINTS]
    t = max(0.0, float(elapsed))
    if t >= TASK_SECONDS - HOLD_S:
        x, y = WAYPOINTS[-1]
        return np.array([x, y, z, _yaw_toward(pts[-2], pts[-1])])
    remaining = min(t * SPEED_MPS, sum(math.dist(a, b) for a, b in zip(pts, pts[1:])))
    for a, b in zip(pts[:-1], pts[1:]):
        seg = math.dist(a, b)
        if remaining <= seg or (a, b) == (pts[-2], pts[-1]):
            frac = 0.0 if seg <= 1e-12 else min(1.0, remaining / seg)
            return np.array([a[0] + frac * (b[0] - a[0]), a[1] + frac * (b[1] - a[1]),
                             z, _yaw_toward(a, b)])
        remaining -= seg
    return np.array([pts[-1][0], pts[-1][1], z, _yaw_toward(pts[-2], pts[-1])])


def within_corridor(anchor, pose):
    dx, dy = pose[:2] - anchor[:2]
    c, s = math.cos(anchor[3]), math.sin(anchor[3])
    x, y, z = c * dx + s * dy, -s * dx + c * dy, pose[2] - anchor[2]
    box_x, box_y = x - BOX_CENTER[0], y - BOX_CENTER[1]
    clearance = math.hypot(max(0., abs(box_x) - BOX_HALF_WIDTH),
                           max(0., abs(box_y) - BOX_HALF_WIDTH))
    if (clearance < .45 or math.hypot(x - MAIN_PILLAR[0], y - MAIN_PILLAR[1]) < 1.20
            or math.hypot(x - SIDE_PILLAR[0], y - SIDE_PILLAR[1]) < 1.00):
        return False
    local_plan = [(sx, -sy) for sx, sy in PLAN_STAGE]
    pts = [(0., 0.), *local_plan] if local_plan else [(0., 0.), *WAYPOINTS]
    # point to polyline
    best = float('inf')
    for a, b in zip(pts, pts[1:]):
        ax, ay = a; bx, by = b
        ux, uy = bx - ax, by - ay
        den = ux * ux + uy * uy
        t = 0.0 if den <= 1e-12 else max(0., min(1., ((x - ax) * ux + (y - ay) * uy) / den))
        best = min(best, math.hypot(x - (ax + t * ux), y - (ay + t * uy)))
    if not -.9 <= z <= 1.80:
        return False
    if best <= .80:
        return True
    # Near the final goal a sparse 3-D plan may be overshot while braking;
    # keep the arrival neighbourhood tolerant (obstacle checks above still apply).
    gx, gy = GOAL_STAGE[0], -GOAL_STAGE[1]
    gdx, gdy = gx - anchor[0], gy - anchor[1]
    gxp = c * gdx + s * gdy
    gyp = -s * gdx + c * gdy
    return bool(math.hypot(x - gxp, y - gyp) <= 1.20)
