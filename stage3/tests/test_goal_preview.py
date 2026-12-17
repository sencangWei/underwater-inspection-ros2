import numpy as np
import pytest
from goal_preview import route


def scene():
    shape = (35, 35, 35)
    return dict(frame='stage3_odom', origin=np.array([-1.75, -1.75, -3.75]),
                resolution=.1, body=np.array([0., 0., -2.]), stamp=1,
                state=np.zeros(shape, dtype=int), measured=np.ones(shape, bool),
                log_odds=np.full(shape, -3.))


def test_depth_positive_down():
    result = route(scene(), [.5, 0., 2.3])
    assert result['strict_path']
    assert result['path'][-1] == [.5, 0., -2.3]


def test_unobserved_and_blocked_are_distinct():
    grid = scene()
    grid['state'][:] = -1
    grid['measured'][:] = False
    result = route(grid, [.5, 0., 2.])
    assert result['path'] and not result['strict_path']
    grid['state'][22, 17, 17] = 1
    assert not route(grid, [.5, 0., 2.])['path']


@pytest.mark.parametrize('goal', [[100, 0, 2], [0, 0, -2], [0, np.nan, 2], [0, 0]])
def test_invalid_goal(goal):
    with pytest.raises(ValueError):
        route(scene(), goal)
