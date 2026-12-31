import numpy as np
import pytest

from experiments.probes.b0_position_errors import position_errors


def test_horizontal_distances_and_absolute_depth_do_not_cancel():
    err = np.array([[3., 4., -2.], [-3., -4., 2.], [0, 0, 0]])
    s = position_errors(err)
    assert s['xy_cm']['mean'] == pytest.approx(10 / 3)
    assert s['depth_cm']['mean'] == pytest.approx(4 / 3)
    assert s['xy_cm']['peak'] == 5
    assert s['depth_cm']['peak'] == 2
    assert s['xy_cm']['n'] == 3


def test_p95_is_not_peak_or_rmse():
    e = np.zeros((101, 3))
    e[:, 2] = np.arange(101)
    z = position_errors(e)['depth_cm']
    assert (z['mean'], z['p95'], z['peak']) == (50, 95, 100)
    assert z['rmse'] > z['mean']


@pytest.mark.parametrize('err', [np.zeros((0, 3)), np.zeros((3, 2)), [[1., np.nan, 0.]]])
def test_incomplete_input_never_looks_like_zero_error(err):
    with pytest.raises(ValueError):
        position_errors(err)
