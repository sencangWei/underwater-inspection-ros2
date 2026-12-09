import json
import math
from pathlib import Path
import sys

import pytest

STAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(STAGE))
from pipe_underpass import evaluate, grid_astar, segment_to_segment


def fixture():
    return json.loads((STAGE/'config/pipe_underpass.json').read_text())


def test_known_pipe_requires_depth_change_and_restores_original_depth():
    config = fixture()
    audit = evaluate(config)
    assert audit['passed']
    cases = audit['cases']
    assert cases['fixed_depth']['status'] == cases['blocked_underpass']['status'] == 'no_route'
    actual = cases['underpass']
    path = actual['path_ned_m']
    assert list(path[0]) == config['start_ned_m']
    assert list(path[-1]) == config['goal_ned_m']
    assert actual['under_pipe_depth_m'] > 3.27
    assert actual['max_depth_m'] > path[0][2]

    # Independent check for this scene: with all east coordinates in the pipe's
    # axial extent, horizontal cross-section distance is just the N/D distance.
    # Sample densely along the returned short route, including its interiors.
    pipe = config['pipe']
    n, _, d = pipe['axis_start_ned_m']
    axial_lo, axial_hi = sorted((pipe['axis_start_ned_m'][1], pipe['axis_end_ned_m'][1]))
    radii = pipe['radius_m']+config['robot_radius_m']
    gaps = []
    for a, b in zip(path, path[1:]):
        for i in range(2001):
            x, y, z = (u+(v-u)*i/2000 for u,v in zip(a,b))
            assert axial_lo <= y <= axial_hi
            gaps.append(math.hypot(x-n,z-d)-radii)
    assert min(gaps) > config['margin_m']
    assert min(gaps) == pytest.approx(actual['min_obstacle_clearance_m'], abs=2e-5)


def test_continuous_segment_detects_an_obstacle_between_free_endpoints():
    pipe_start, pipe_end = (1., -1., 2.), (1., 1., 2.)
    a, b = (0., 0., 2.), (2., 0., 2.)
    assert segment_to_segment(a, a, pipe_start, pipe_end) == pytest.approx(1.)
    assert segment_to_segment(b, b, pipe_start, pipe_end) == pytest.approx(1.)
    assert segment_to_segment(a, b, pipe_start, pipe_end) == 0.
    assert segment_to_segment((0., 2., 2.), (2., 2., 2.), pipe_start, pipe_end) == pytest.approx(1.)


def test_search_can_go_up_if_only_the_upper_corridor_is_free():
    p, q = (2., -1., 2.4), (2., 1., 2.4)

    def clear(a, b):
        return (all(-.1 <= x <= 4.1 and -.6 <= y <= .6 and 1.4 <= d <= 2.6 for x,y,d in (a,b))
                and segment_to_segment(a,b,p,q) > .6)

    start, goal = (0., 0., 2.4), (4., 0., 2.4)
    assert grid_astar(start,goal,.2,clear,fixed_depth=True) == []
    route = grid_astar(start,goal,.2,clear)
    assert route and min(v[2] for v in route) < 2.4
    assert all(clear(a,b) for a,b in zip(route,route[1:]))


def test_endpoints_on_pipe_rejected_and_ned_sign_required():
    config = fixture()
    config['start_ned_m'][0] = 3.9
    with pytest.raises(ValueError, match='collides'):
        evaluate(config)
    config['frame'] = 'enu'
    with pytest.raises(ValueError, match='expected local NED'):
        evaluate(config)


def test_not_silently_snapping_a_free_off_grid_goal():
    config = fixture()
    config['goal_ned_m'][0] = 8.05
    with pytest.raises(ValueError, match='start-aligned grid'):
        evaluate(config)
