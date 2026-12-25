"""Core sonar cloud helpers (b0.mapping.sonar_cloud) direct tests."""

from collections import OrderedDict
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import sonar_hardware as hardware
from b0.mapping.sonar_cloud import (
    decode_fls,
    downsample_into,
    fan_directions,
    pose_at,
    scan_body_points,
)


def _image(shape=(256, 128), peak_row=100, strength=80, rows=None):
    image = np.zeros(shape, dtype=np.uint8)
    image[rows if rows is not None else np.full(shape[1], peak_row), np.arange(shape[1])] = strength
    return image


def _message(image, frame_id, stamp_ns):
    return SimpleNamespace(
        encoding="mono8", width=int(image.shape[1]), height=int(image.shape[0]),
        step=int(image.shape[1]), data=image.tobytes(),
        header=SimpleNamespace(
            frame_id=frame_id,
            stamp=SimpleNamespace(sec=stamp_ns // 1_000_000_000,
                                  nanosec=stamp_ns % 1_000_000_000)))


def test_fan_directions_and_decode_fls_match_geometry():
    spec = hardware.layout_for("legacy").fls
    directions = fan_directions(spec.beams, spec.horizontal_fov)
    assert directions.shape == (spec.beams, 3)
    assert np.allclose(np.linalg.norm(directions, axis=1), 1.0)
    assert np.allclose(directions[:, 1], 0.0)

    image = _image((spec.bins, spec.beams), peak_row=100)
    points = decode_fls(_message(image, spec.frame, 5_000_000_000), spec, directions)
    assert len(points) == spec.beams
    expected_range = spec.range_min + (spec.bins - 1 - 100 + .5) * (spec.range_max - spec.range_min) / spec.bins
    assert np.allclose(np.linalg.norm(points, axis=1), expected_range)

    weak = _image((spec.bins, spec.beams), strength=10)
    assert decode_fls(_message(weak, spec.frame, 6_000_000_000), spec).shape == (0, 3)
    with pytest.raises(ValueError):
        decode_fls(_message(image, "wrong_frame", 7_000_000_000), spec)


def test_pose_at_is_bounded_two_sided_only():
    lo, hi = 1_000_000_000, 1_100_000_000
    poses = OrderedDict([
        (lo, (np.zeros(3), Rotation.identity())),
        (hi, (np.array([2.0, 0.0, 0.0]), Rotation.from_euler("z", 0.2))),
    ])
    assert pose_at(poses, lo - 1) is None
    assert pose_at(poses, hi + 1) is None
    p, r, ticks = pose_at(poses, (lo + hi) // 2)
    assert ticks == (lo, hi)
    assert p == pytest.approx([1.0, 0.0, 0.0])
    assert r.as_euler("xyz")[2] == pytest.approx(0.1, abs=1e-9)


def test_downsample_keeps_first_measured_endpoint_and_scan_body_points():
    voxels = {}
    downsample_into(voxels, np.array([[0.01, 0.02, 0.03], [0.02, 0.01, 0.03]]), 0.06)
    assert len(voxels) == 1
    assert next(iter(voxels.values())).tolist() == [0.01, 0.02, 0.03]

    scan = SimpleNamespace(
        valid_mask=np.array([True, False, True]),
        azimuth_rad=np.array([0.0, 0.0, np.pi / 2]),
        elevation_rad=np.array([0.0, 0.0, 0.0]),
        ranges_m=np.array([1.0, np.nan, 2.0]),
    )
    points = scan_body_points(scan)
    assert np.allclose(points, [[1.0, 0.0, 0.0], [0.0, 2.0, 0.0]])
