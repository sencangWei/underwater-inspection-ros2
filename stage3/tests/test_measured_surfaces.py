from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_surface_with_sonar import supported_subset
from reconstruct_stereo_surface import View, cloud_xyz, left_right_gate, patch_faces, view_support


def test_reverse_disparity_requires_mutual_match_and_texture():
    left = np.zeros((2, 12))
    left[:, 5] = 2.
    right = np.zeros_like(left)
    right[0, 3] = 2.1
    right[1, 3] = 4.
    textured = np.ones(left.shape, dtype=bool)
    mask = left_right_gate(left, right, textured, textured)
    assert np.argwhere(mask).tolist() == [[0, 5]]
    textured[0, 3] = False
    assert not left_right_gate(left, right, textured, textured).any()


def test_view_consistency_rejects_missing_depth_and_no_parallax():
    k = (100., 100., 50., 50.)
    depth = np.full((100, 100), 2., dtype=float)
    a = View(1, np.zeros(3), Rotation.identity(), k, depth, None, 'first')
    b = View(2, np.array((.2, 0., 0.)), Rotation.identity(), k, depth.copy(), None, 'first')
    x = np.array([50])
    point = cloud_xyz(np.array([2.]), x, x, k)
    assert view_support(point, x, x, a, b, 12.).tolist() == [True]
    b.depth[50, 40] = 0.
    assert view_support(point, x, x, a, b, 12.).tolist() == [False]
    assert view_support(point, x, x, a, a, 12.).tolist() == [False]


def test_mesh_never_bridges_a_missing_corner_or_long_edge():
    cell = np.array([[0, 1], [2, 3]])
    xyz = np.array([[0, 0, 0], [.04, 0, 0], [0, .04, 0], [.04, .04, 0]])
    assert len(patch_faces(cell, xyz)) == 2
    cell[1, 1] = -1
    assert len(patch_faces(cell, xyz)) == 0
    cell[1, 1] = 3
    xyz[3, 2] = .5
    assert len(patch_faces(cell, xyz)) == 1


def test_sonar_gate_does_not_assign_or_inherit_height():
    optical = np.array([[0., 0., -2.], [.06, .04, -4.], [1., 2., -1.], [.03, .01, -.8]])
    faces = np.array([[0, 1, 2], [0, 1, 3]])
    sonar = np.array([[0., 0., 99.]])  # intentionally unrelated elevation
    keep, tri = supported_subset(optical, faces, sonar)
    assert keep.tolist() == [True, True, False, True]
    assert tri.tolist() == [[0, 1, 2]]
    assert optical[keep, 2].tolist() == [-2., -4., -.8]
