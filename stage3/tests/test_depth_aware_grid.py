from pathlib import Path
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'stage3'), str(ROOT / 'stage4')]

from depth_aware_grid import (column_corners, contradicted_in_view, on_published_lattice,
                              project_depth_band, screen_unconfirmed_occupancy)
from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume


def test_slab_does_not_make_incomplete_columns_free():
    voxels = np.full((4, 1, 5), FREE, dtype=np.int8)
    voxels[0, 0, 0] = OCCUPIED   # Obstacle outside of the current travel depth.
    voxels[1, 0, 2] = UNKNOWN
    voxels[2, 0, 2] = OCCUPIED   # In-band thin obstacle.
    voxels[3, 0, 2:4] = OCCUPIED
    vol = Volume(voxels, (0., 0., 0.), 1., 'local_ned')
    args = (vol, (2., .5, 2.5), (0., 0., 1.), 1.)
    ordinary = project_depth_band(*args)
    structure = project_depth_band(*args, corroborate=True)
    np.testing.assert_array_equal(ordinary[:, 0], (FREE, UNKNOWN, OCCUPIED, OCCUPIED))
    np.testing.assert_array_equal(structure[:, 0], (FREE, UNKNOWN, UNKNOWN, OCCUPIED))
    np.testing.assert_array_equal(ordinary == FREE, structure == FREE)


def test_tilt_and_missed_depth_extent_are_conservative():
    voxels = np.full((2, 1, 3), FREE, dtype=np.int8)
    voxels[0, 0, 1] = OCCUPIED
    vol = Volume(voxels, (0., 0., 0.), 1., 'local_ned')
    normal = np.array([.2, 0., 1.])
    normal /= np.linalg.norm(normal)
    # At x=0, the band is pushed downward enough to intersect the obstacle
    # even though the band centre at x=.5 would miss it without edge margin.
    result = project_depth_band(vol, (0., .5, .91), normal, .10)
    assert result[0, 0] == OCCUPIED
    assert project_depth_band(vol, (1., .5, .1), (0., 0., 1.), .2)[1, 0] == UNKNOWN
    with pytest.raises(ValueError, match='near-horizontal'):
        project_depth_band(vol, (0., .5, .91), (1., 0., 0.), .10)


def test_shifted_grid_requires_whole_footprint_and_preserves_unknown():
    cells = np.array([[FREE, FREE], [OCCUPIED, FREE]])
    centers = np.array([[[1., .5], [1.5, 1.5]], [[.25, .5], [.5, 1.5]]])
    original = np.array([[FREE, UNKNOWN], [FREE, FREE]])
    actual = on_published_lattice(cells, (0., 0., 0.), centers, 1., original)
    np.testing.assert_array_equal(actual, [[OCCUPIED, UNKNOWN], [UNKNOWN, FREE]])


def test_repeat_view_screen_keeps_unknown_and_free_masks_safe():
    original = np.array([[OCCUPIED, OCCUPIED, OCCUPIED, UNKNOWN, FREE]])
    lattice = np.array([[[0., 0.], [.2, 0.], [.8, 0.], [.9, 0.], [1., 0.]]])
    observed = np.array([[0., 0.], [.2, 0.], [.8, 0.], [.9, 0.], [1., 0.]])
    confirmed = np.array([[0., 0.], [.9, 0.]])
    screened = screen_unconfirmed_occupancy(original, lattice, observed, confirmed, .11)
    np.testing.assert_array_equal(screened, [[OCCUPIED, UNKNOWN, OCCUPIED, UNKNOWN, FREE]])
    np.testing.assert_array_equal(screened == FREE, original == FREE)
    np.testing.assert_array_equal(
        screen_unconfirmed_occupancy(original, lattice, observed, confirmed[:0], .11), original)


def test_positive_free_evidence_requires_entire_projected_column_return():
    corners = column_corners(np.array([[0., 0.], [1.5, 0.]]), .10,
                             np.array([0., 0., 2.]), np.array([0., 0., 1.]), .43)
    k = (20., 20., 12., 12.)
    depth = np.full((25, 25), 3., dtype=float)
    np.testing.assert_array_equal(contradicted_in_view(corners, k, depth, .15), [True, False])
    depth[12, 12] = 0.
    assert not contradicted_in_view(corners[:1], k, depth, .15)[0]
    depth[12, 12] = 2.45  # Deeper than the far corner but within stereo margin.
    assert not contradicted_in_view(corners[:1], k, depth, .15)[0]
