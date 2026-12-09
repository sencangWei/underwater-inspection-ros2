"""Isolated 3-D grid search against one known transverse pipe, not a controller."""

import heapq
import math
import time


AXIS_STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))
EPS = 1e-9


def sub(a, b):
    return tuple(x-y for x, y in zip(a, b))


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def at(a, direction, t):
    return tuple(x+t*v for x, v in zip(a, direction))


def point_to_segment(point, a, b):
    u = sub(b, a)
    length_sq = dot(u, u)
    t = min(1., max(0., dot(sub(point, a), u)/length_sq)) if length_sq else 0.
    return math.dist(point, at(a, u, t))


def segment_to_segment(a, b, c, d):
    """Minimum continuous distance, including cap, parallel and degenerate cases."""
    best = min(point_to_segment(a, c, d), point_to_segment(b, c, d),
               point_to_segment(c, a, b), point_to_segment(d, a, b))
    u, v, w = sub(b, a), sub(d, c), sub(a, c)
    uu, vv, uv, uw, vw = dot(u, u), dot(v, v), dot(u, v), dot(u, w), dot(v, w)
    determinant = uu*vv-uv*uv
    if determinant > 1e-14*uu*vv:
        t, s = (uv*vw-vv*uw)/determinant, (uu*vw-uv*uw)/determinant
        if 0. <= t <= 1. and 0. <= s <= 1.:
            best = min(best, math.dist(at(a, u, t), at(c, v, s)))
    return best


def shorten(path, edge_free):
    """Skip grid corners only when the continuous replacement segment is checked."""
    route = [path[0]]
    i = 0
    while i+1 < len(path):
        j = len(path)-1
        while j > i+1 and not edge_free(path[i], path[j]):
            j -= 1
        route.append(path[j])
        i = j
    return route


def grid_astar(start, goal, step, edge_free, fixed_depth=False):
    """A* on six-connected XYZ cells. The test grid is anchored at the start."""
    first = (0, 0, 0)
    last = tuple(round((b-a)/step) for a, b in zip(start, goal))

    def position(cell):
        return tuple(start[i]+step*cell[i] for i in range(3))

    if not edge_free(start, start) or not edge_free(goal, goal):
        raise ValueError('start or goal collides with the known fixture')
    if math.dist(position(last), goal) > EPS:
        raise ValueError('demo goal must be on the start-aligned grid')
    if first == last:
        return [start]
    queue = [(math.dist(first, last), 0, first)]
    cost, parents = {first: 0}, {}
    while queue:
        _, dist, cell = heapq.heappop(queue)
        if dist != cost[cell]:
            continue
        if cell == last:
            path = [goal]
            while cell != first:
                cell = parents[cell]
                path.append(position(cell))
            return shorten(path[::-1], edge_free)
        a = position(cell)
        for delta in (AXIS_STEPS[:4] if fixed_depth else AXIS_STEPS):
            nxt = tuple(x+y for x, y in zip(cell, delta))
            if dist+1 >= cost.get(nxt, math.inf) or not edge_free(a, position(nxt)):
                continue
            cost[nxt], parents[nxt] = dist+1, cell
            heapq.heappush(queue, (dist+1+math.dist(nxt, last), dist+1, nxt))
    return []


def evaluate(scene):
    """Return separate baseline, positive and blocked-underpass run evidence."""
    if scene.get('frame') != 'local_ned':
        raise ValueError('expected local NED with depth positive down')
    bounds = tuple(tuple(v) for v in scene['bounds_ned_m'])
    start, goal = tuple(scene['start_ned_m']), tuple(scene['goal_ned_m'])
    pipe = scene['pipe']
    p, q = tuple(pipe['axis_start_ned_m']), tuple(pipe['axis_end_ned_m'])
    radius, robot, margin, step = (pipe['radius_m'], scene['robot_radius_m'],
                                   scene['margin_m'], scene['resolution_m'])
    blocked_max = scene['blocked_depth_max_m']
    if (len(bounds) != 3 or any(len(pair) != 2 for pair in bounds)
            or any(len(pt) != 3 for pt in (start, goal, p, q))
            or not all(math.isfinite(v) for v in (*start, *goal, *p, *q,
                           *(x for b in bounds for x in b), radius, robot, margin, step, blocked_max))
            or min(radius, robot, margin, step) <= 0):
        raise ValueError('invalid fixture geometry')
    if (abs(p[0]-q[0]) > EPS or abs(p[2]-q[2]) > EPS or abs(start[2]-goal[2]) > EPS
            or not start[0] < p[0] < goal[0] or abs(p[1]-q[1]) <= EPS
            or not bounds[2][0] < blocked_max < bounds[2][1]):
        raise ValueError('expected a transverse horizontal pipe between same-depth endpoints')

    def clearance(a, b):
        return segment_to_segment(a, b, p, q)-radius-robot

    def one(fixed, blocked):
        inset = robot + margin
        boundary = bounds if not blocked else (*bounds[:2], (bounds[2][0], blocked_max))
        limits = tuple((lo+inset, hi-inset) for lo, hi in boundary)

        def inside(point):
            return all(lo-EPS <= v <= hi+EPS for v, (lo, hi) in zip(point, limits))

        def edge_free(a, b):
            return inside(a) and inside(b) and clearance(a, b) > margin+EPS

        t0 = time.perf_counter()
        path = grid_astar(start, goal, step, edge_free, fixed_depth=fixed)
        result = dict(status='planned' if path else 'no_route', path_ned_m=path,
                      planning_ms=(time.perf_counter()-t0)*1000)
        if path:
            edges = list(zip(path, path[1:]))
            crossing_depths = [a[2]+(b[2]-a[2])*(p[0]-a[0])/(b[0]-a[0])
                               for a, b in edges if a[0]!=b[0]
                               and min(a[0],b[0])<=p[0]<=max(a[0],b[0])]
            result.update(min_obstacle_clearance_m=min(clearance(a,b) for a,b in edges),
                          length_m=sum(math.dist(a,b) for a,b in edges),
                          max_depth_m=max(a[2] for a in path),
                          under_pipe_depth_m=min(crossing_depths),
                          all_segments_clear=all(edge_free(a,b) for a,b in edges))
        return result

    cases = dict(fixed_depth=one(True, False), underpass=one(False, False), blocked_underpass=one(False, True))
    route = cases['underpass']
    passed = (cases['fixed_depth']['status'] == cases['blocked_underpass']['status'] == 'no_route'
              and route['status']=='planned' and route['all_segments_clear']
              and route['under_pipe_depth_m'] > p[2]+radius+robot+margin
              and route['path_ned_m'][-1] == goal)
    return dict(scene=scene, cases=cases, passed=passed,
                scope='known synthetic geometry only; no sensor feedback, no control or real-time claim')
