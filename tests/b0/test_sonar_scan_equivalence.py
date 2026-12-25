"""Golden equivalence between the raw-image path and the SonarScan path."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from b0.adapters.ros2.scan_codec import from_ros_message, to_ros_message
from b0.adapters.sim_stonefish.echo_adapter import decode_echo_message
from b0.adapters.sim_stonefish.omni_adapter import OMNISCAN3D_TOPICS, decode_omni_message
import sonar_hardware as hardware
from live_opti_acoustic_cloud import decode_fls, fan_directions, scan_matches_spec


def _image_message(image, stamp_ns, frame_id):
    width, height = int(image.shape[1]), int(image.shape[0])
    return SimpleNamespace(
        encoding="mono8", width=width, height=height, step=width,
        data=np.asarray(image, dtype=np.uint8).tobytes(),
        header=SimpleNamespace(
            frame_id=frame_id,
            stamp=SimpleNamespace(sec=stamp_ns // 1_000_000_000,
                                  nanosec=stamp_ns % 1_000_000_000)),
    )


def _peak_image(seed, bins, beams):
    rng = np.random.default_rng(seed)
    image = np.zeros((bins, beams), dtype=np.uint8)
    image[rng.integers(0, bins, beams), np.arange(beams)] = rng.integers(0, 255, beams)
    return image


def _scan_body_points(scan, mount_p):
    valid = scan.valid_mask
    az = scan.azimuth_rad[valid]
    el = scan.elevation_rad[valid]
    rng = scan.ranges_m[valid]
    directions = np.column_stack((
        np.cos(el) * np.cos(az),
        np.cos(el) * np.sin(az),
        np.sin(el),
    ))
    return mount_p + directions * rng[:, None]


def test_echo_image_and_scan_paths_agree_on_body_points():
    spec = hardware.layout_for("echo_omniscan3d").fls
    image = _peak_image(1, spec.bins, spec.beams)
    stamp_ns = 12_345_678_000
    msg = _image_message(image, stamp_ns, spec.frame)
    mount_p, mount_r = hardware.mount(spec)
    local = decode_fls(msg, spec, fan_directions(spec.beams, spec.horizontal_fov))
    image_points = mount_p + mount_r.apply(local)

    received = from_ros_message(to_ros_message(decode_echo_message(msg)))
    assert scan_matches_spec(received, spec)
    scan_points = _scan_body_points(received, mount_p)
    assert received.valid_mask.sum() == len(local) > 0
    assert scan_points == pytest.approx(image_points, abs=1e-4)


@pytest.mark.parametrize("side, index", [("port", 0), ("stbd", 1)])
def test_omni_image_and_scan_paths_agree_on_body_points(side, index):
    spec = hardware.layout_for("echo_omniscan3d").omniscan[index]
    assert spec.sensor_id == f"omniscan3d_{side}"
    image = _peak_image(2 + index, spec.bins, spec.beams)
    stamp_ns = 98_765_432_000
    msg = _image_message(image, stamp_ns, spec.frame)
    mount_p, mount_r = hardware.mount(spec)
    local = decode_fls(msg, spec, fan_directions(spec.beams, spec.horizontal_fov))
    image_points = mount_p + mount_r.apply(local)

    received = from_ros_message(to_ros_message(decode_omni_message(msg, side=side)))
    assert scan_matches_spec(received, spec)
    scan_points = _scan_body_points(received, mount_p)
    assert received.valid_mask.sum() == len(local) > 0
    assert scan_points == pytest.approx(image_points, abs=1e-4)


def test_scan_profile_mismatch_is_rejected():
    spec = hardware.layout_for("echo_omniscan3d").fls
    scan = decode_echo_message(_image_message(_peak_image(3, spec.bins, spec.beams),
                                              1_000_000_000, spec.frame))
    assert scan_matches_spec(scan, spec)
    assert not scan_matches_spec(scan, replace(spec, xyz=(0.30, 0.0, 0.10)))
    assert not scan_matches_spec(scan, replace(spec, horizontal_fov=110.0))
    assert not scan_matches_spec(scan, replace(spec, sensor_id="other"))
    assert not scan_matches_spec(replace(scan, profile=None), spec)
    assert not scan_matches_spec(replace(scan, frame_id="other_frame"), spec)


def test_omni_topics_match_yaml_layout():
    layout = hardware.layout_for("echo_omniscan3d")
    assert OMNISCAN3D_TOPICS == tuple(s.topic for s in layout.omniscan)
    assert tuple(s.scan_topic for s in layout.omniscan) == (
        "/b0/sensors/sonar/omniscan3d_port/scan",
        "/b0/sensors/sonar/omniscan3d_stbd/scan",
    )
