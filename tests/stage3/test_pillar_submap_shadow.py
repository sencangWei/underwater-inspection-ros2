from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pillar_submap_shadow import PillarShadow, observable_step


def test_single_wall_keeps_tangent_unconstrained():
    normals = np.tile([1., 0.], (100, 1))
    shift, rank = observable_step(normals, np.full(100, .02))
    assert rank == 1
    np.testing.assert_allclose(shift, [-.02, 0.])


def test_shadow_recovers_translation_without_writing_to_input():
    a, b = np.meshgrid(np.arange(-.4, .4, .02), np.arange(-.3, .3, .02))
    wall = np.column_stack((a.ravel(), np.zeros(a.size), b.ravel()))
    points = np.vstack((wall, wall[:, [1, 0, 2]]+[1, 0, 0]))
    moved = points + [.03, -.02, 0.]
    model = PillarShadow()
    model.feed(1, 'a', points, 'upper')
    model.feed(2, 'a', None, 'descent')
    result = model.feed(3, 'a', moved, 'lower')
    assert result['rank'] == 2
    np.testing.assert_allclose(result['shift_m'], [-.03, .02], atol=.001)
    np.testing.assert_array_equal(moved, points+[.03, -.02, 0.])
    with pytest.raises(ValueError):
        model.feed(3, 'a', moved, 'lower')
    with pytest.raises(ValueError):
        model.feed(4, 'b', moved, 'lower')


def test_unknown_space_rejected():
    points = np.random.default_rng(42).uniform(size=(1000, 3))
    points[:, 0] = 0
    model = PillarShadow()
    model.feed(1, 'a', points, 'upper')
    model.feed(2, 'a', None, 'descent')
    assert model.feed(3, 'a', points+10, 'lower')['reason'] == 'coverage'
