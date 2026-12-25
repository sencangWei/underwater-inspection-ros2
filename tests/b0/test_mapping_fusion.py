"""Core mapping fusion helpers: fls_free and fusion (fuse_* pure logic)."""

import numpy as np
import pytest
from scipy.spatial import cKDTree

import sonar_hardware as hardware
from b0.mapping.fls_free import MARGIN_M, free_ranges
from b0.mapping.fusion import (
    carve_frame,
    evaluate,
    find_shift,
    lookup_transform,
    no_return_limits,
    occ_points,
)
from b0.mapping.volume import FREE, OCCUPIED, Volume


def test_fls_free_requires_supported_detection():
    image = np.zeros((256, 128), dtype=np.uint8)
    assert not free_ranges(image).any()
    image[155, 62:67] = 50
    assert np.flatnonzero(free_ranges(image)).tolist() == [63, 64, 65]


def test_no_return_limits_and_transform_lookup():
    spec = hardware.layout_for("legacy").fls
    image = np.zeros((spec.bins, spec.beams), dtype=np.uint8)
    limits = no_return_limits(image, 2.0, spec)
    assert np.allclose(limits[1:-1], 2.0 - MARGIN_M)
    assert limits[0] == 0.0 and limits[-1] == 0.0

    times = [10, 20]
    transforms = [(np.zeros(3), None), (np.ones(3), None)]
    translation, _, found = lookup_transform(times, transforms, 15)
    assert found and np.allclose(translation, 0.0)
    translation, _, found = lookup_transform(times, transforms, 5)
    assert not found and np.allclose(translation, 0.0)


def test_carve_frame_votes_free_voxels_and_stops_at_occupied():
    volume = Volume(np.full((20, 10, 10), FREE, dtype=np.int8), (0., 0., 0.), 0.1, "local_ned")
    volume.voxels[10, 5, 5] = OCCUPIED
    votes = np.zeros(volume.voxels.size, dtype=np.int32)
    valid, visited = carve_frame(
        np.array([0.05, 0.55, 0.55]), np.array([[1.0, 0.0, 0.0]]),
        np.array([1.0]), volume, 0.05, votes, 0.0)
    assert valid > 0 and visited > 0
    row = votes.reshape(volume.voxels.shape)[:, 5, 5]
    assert row[:10].max() >= 1
    assert row[11:].sum() == 0


def test_evaluate_and_find_shift_on_small_volumes():
    volume = Volume(np.full((20, 20, 20), FREE, dtype=np.int8), (0., 0., 0.), 0.1, "local_ned")
    volume.voxels[4:7, 4:7, 4:7] = OCCUPIED
    metrics = evaluate(volume, 0.2, 1.5, 2.5)
    assert metrics["occupied"] == 27 and metrics["free"] > 0
    assert metrics["union_cells"] > 0 and metrics["components"] >= 1

    tree = cKDTree(occ_points(volume))
    shifted = Volume(np.full((20, 20, 20), FREE, dtype=np.int8), (0., 0., 0.), 0.1, "local_ned")
    shifted.voxels[5:8, 4:7, 4:7] = OCCUPIED
    shift, diagnostics = find_shift(shifted, tree, 0.1)
    assert list(shift) == [-1, 0, 0]
    assert diagnostics["best_fine"][2:] == (-1, 0, 0)
