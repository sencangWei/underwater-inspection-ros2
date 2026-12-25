"""Isolated 3-D grid search against one known transverse pipe, not a controller.

The generic grid search and segment geometry live in ``b0.mapping.grid_astar``;
this legacy module keeps ``evaluate`` and re-exports the moved helpers.
"""

import math
import sys
import time
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.mapping.grid_astar import (  # noqa: E402
    AXIS_STEPS,
    EPS,
    at,
    dot,
    grid_astar,
    point_to_segment,
    segment_to_segment,
    shorten,
    sub,
)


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
