import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from b0.adapters.sim_stonefish import decode_echo_image, echo_body_directions, echo_profile
from b0.localization.factors import EchoRangeFactorPlugin


def _image_with_peak(profile, beam, range_m, strength=80):
    bin_m = (profile.range_max_m - profile.range_min_m) / profile.bins
    row = int(round(profile.bins - 0.5 - (range_m - profile.range_min_m) / bin_m))
    row = min(max(row, 0), profile.bins - 1)
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    image[row, beam] = strength
    return image


def _centre_beam(profile):
    dirs = echo_body_directions(profile)
    az = np.arctan2(dirs[:, 1], dirs[:, 0])
    el = np.arctan2(dirs[:, 2], np.hypot(dirs[:, 0], dirs[:, 1]))
    return int(np.argmin(np.abs(az) + np.abs(el)))


def test_echo_range_factor_vertical_slice():
    profile = echo_profile()
    beam = _centre_beam(profile)
    measured_range = 5.0
    scan_image = _image_with_peak(profile, beam, measured_range)
    scan = decode_echo_image(scan_image, stamp_ns=10, profile=profile)

    azimuth = float(scan.azimuth_rad[beam])
    elevation = float(scan.elevation_rad[beam])
    direction = np.array([
        np.cos(elevation) * np.cos(azimuth),
        np.cos(elevation) * np.sin(azimuth),
        np.sin(elevation),
    ])
    mount = np.asarray(profile.mount_xyz_m, dtype=float)
    landmark_body = mount + measured_range * direction

    pose_pos = np.array([1.5, -2.0, 0.5])
    rotation = Rotation.from_euler("xyz", [0.05, -0.03, 0.7])
    pose_quat = rotation.as_quat()
    landmark_world = pose_pos + rotation.apply(landmark_body)

    residuals = EchoRangeFactorPlugin().evaluate(
        scan,
        pose_position_m=pose_pos,
        pose_orientation_xyzw=pose_quat,
        landmark_ids=[101],
        landmark_positions_m=[landmark_world],
    )
    assert len(residuals) == 1
    result = residuals[0]
    assert result.beam_index == beam
    assert result.landmark_id == 101
    assert result.measured_range_m == pytest.approx(measured_range, abs=0.06)
    assert result.residual_m == pytest.approx(0.0, abs=0.08)
    assert result.score < 1.0


def test_echo_range_factor_rejects_out_of_gate_and_duplicate_landmarks():
    profile = echo_profile()
    beam = _centre_beam(profile)
    scan = decode_echo_image(
        _image_with_peak(profile, beam, 5.0), stamp_ns=10, profile=profile)
    plugin = EchoRangeFactorPlugin()
    landmark = np.array([profile.mount_xyz_m[0] + 20.0, 0.0, profile.mount_xyz_m[2]])
    assert plugin.evaluate(
        scan,
        pose_position_m=(0.0, 0.0, 0.0),
        pose_orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        landmark_ids=[1],
        landmark_positions_m=[landmark],
    ) == ()
    # Two identical landmarks at the same range/angle create an ambiguous match.
    landmark = np.array([profile.mount_xyz_m[0] + 5.0, 0.0, profile.mount_xyz_m[2]])
    assert plugin.evaluate(
        scan,
        pose_position_m=(0.0, 0.0, 0.0),
        pose_orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        landmark_ids=[1, 2],
        landmark_positions_m=[landmark, landmark],
    ) == ()
