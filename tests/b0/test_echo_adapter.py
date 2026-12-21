from types import SimpleNamespace

import numpy as np
import pytest

from b0.adapters.sim_stonefish import (
    ECHO_BODY_FRAME_ID,
    decode_echo_image,
    decode_echo_message,
    echo_body_directions,
    echo_profile,
)


def _peak_row(profile, range_m):
    bin_m = (profile.range_max_m - profile.range_min_m) / profile.bins
    return int(round(profile.bins - 0.5 - (range_m - profile.range_min_m) / bin_m))


def _image_with_peak(profile, beam, range_m, strength=80):
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    row = min(max(_peak_row(profile, range_m), 0), profile.bins - 1)
    image[row, beam] = strength
    return image


def test_echo_profile_and_body_directions():
    profile = echo_profile()
    assert profile.sensor_id == "echo"
    assert profile.sensor_type == "sonar"
    assert profile.beams == 256
    assert profile.bins == 256
    assert profile.range_min_m == 0.2
    assert profile.range_max_m == 30.0
    assert profile.mount_xyz_m == (0.24, 0.0, -0.04)
    dirs = echo_body_directions(profile)
    assert dirs.shape == (256, 3)
    assert np.allclose(np.linalg.norm(dirs, axis=1), 1.0)
    assert np.allclose(dirs[:, 2], 0.0, atol=1e-12)


def test_decode_echo_image_builds_canonical_scan():
    profile = echo_profile()
    beam = 100
    target_range = 5.0
    image = _image_with_peak(profile, beam, target_range, strength=80)
    scan = decode_echo_image(image, stamp_ns=42, profile=profile)
    assert scan.sensor_id == "echo"
    assert scan.stamp_ns == 42
    assert scan.frame_id == ECHO_BODY_FRAME_ID
    assert scan.n_beams == 256
    assert scan.valid_mask.tolist().count(True) == 1
    assert scan.valid_mask[beam]
    bin_m = (profile.range_max_m - profile.range_min_m) / profile.bins
    row = _peak_row(profile, target_range)
    expected = profile.range_min_m + (profile.bins - 1 - row + 0.5) * bin_m
    assert scan.ranges_m[beam] == pytest.approx(expected)
    assert scan.intensities[beam] == 80.0
    dirs = echo_body_directions(profile)
    assert scan.azimuth_rad[beam] == pytest.approx(
        np.arctan2(dirs[beam, 1], dirs[beam, 0]))
    assert scan.elevation_rad[beam] == pytest.approx(0.0, abs=1e-12)


def test_decode_echo_image_marks_weak_returns_invalid():
    profile = echo_profile()
    image = _image_with_peak(profile, 10, 4.0, strength=17)
    scan = decode_echo_image(image, stamp_ns=1, profile=profile, min_peak=18)
    assert not scan.valid_mask.any()
    assert np.isnan(scan.ranges_m).all()


def test_decode_echo_message_matches_image_path():
    profile = echo_profile()
    image = _image_with_peak(profile, 50, 6.0, strength=90)
    stamp = SimpleNamespace(sec=12, nanosec=345)
    msg = SimpleNamespace(
        encoding="mono8",
        width=profile.beams,
        height=profile.bins,
        step=profile.beams,
        data=image.tobytes(),
        header=SimpleNamespace(stamp=stamp),
    )
    scan = decode_echo_message(msg, profile=profile)
    assert scan.stamp_ns == 12 * 1_000_000_000 + 345
    assert scan.valid_mask[50]
    assert scan.intensities[50] == 90.0


def test_decode_echo_image_rejects_wrong_shape():
    profile = echo_profile()
    with pytest.raises(ValueError):
        decode_echo_image(np.zeros((128, 256), dtype=np.uint8), stamp_ns=1, profile=profile)
