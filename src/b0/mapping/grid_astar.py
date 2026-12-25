"""Six-connected grid A* with continuous segment clearance checks."""

import heapq
import math


AXIS_STEPS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))
EPS = 1e-9


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def at(a, direction, t):
    return tuple(x + t * v for x, v in zip(a, direction))


def point_to_segment(point, a, b):
    u = sub(b, a)
    length_sq = dot(u, u)
    t = min(1., max(0., dot(sub(point, a), u) / length_sq)) if length_sq else 0.
    return math.dist(point, at(a, u, t))


def segment_to_segment(a, b, c, d):
    """Minimum continuous distance, including cap, parallel and degenerate cases."""
    best = min(point_to_segment(a, c, d), point_to_segment(b, c, d),
               point_to_segment(c, a, b), point_to_segment(d, a, b))
    u, v, w = sub(b, a), sub(d, c), sub(a, c)
    uu, vv, uv, uw, vw = dot(u, u), dot(v, v), dot(u, v), dot(u, w), dot(v, w)
    determinant = uu * vv - uv * uv
    if determinant > 1e-14 * uu * vv:
        t, s = (uv * vw - vv * uw) / determinant, (uu * vw - uv * uw) / determinant
        if 0. <= t <= 1. and 0. <= s <= 1.:
            best = min(best, math.dist(at(a, u, t), at(c, v, s)))
    return best


def shorten(path, edge_free):
    """Skip grid corners only when the continuous replacement segment is checked."""
    route = [path[0]]
    i = 0
    while i + 1 < len(path):
        j = len(path) - 1
        while j > i + 1 and not edge_free(path[i], path[j]):
            j -= 1
        route.append(path[j])
        i = j
    return route


def grid_astar(start, goal, step, edge_free, fixed_depth=False):
    """A* on six-connected XYZ cells. The test grid is anchored at the start."""
    first = (0, 0, 0)
    last = tuple(round((b - a) / step) for a, b in zip(start, goal))

    def position(cell):
        return tuple(start[i] + step * cell[i] for i in range(3))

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
            nxt = tuple(x + y for x, y in zip(cell, delta))
            if dist + 1 >= cost.get(nxt, math.inf) or not edge_free(a, position(nxt)):
                continue
            cost[nxt], parents[nxt] = dist + 1, cell
            heapq.heappush(queue, (dist + 1 + math.dist(nxt, last), dist + 1, nxt))
    return []


__all__ = [
    "AXIS_STEPS",
    "EPS",
    "at",
    "dot",
    "grid_astar",
    "point_to_segment",
    "segment_to_segment",
    "shorten",
    "sub",
]
