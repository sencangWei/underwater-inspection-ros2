from pathlib import Path
from struct import unpack
from types import SimpleNamespace
import math

import numpy as np
import pytest

from stage3.sonar_cloud import beam_to_cloud, project_msis_beam, sonar_mount


REPO = Path(__file__).resolve().parents[2]


def beam(degrees=27.0):
    return SimpleNamespace(header=SimpleNamespace(frame_id="bluerov2/msis",
                                                  stamp=SimpleNamespace(sec=19, nanosec=7123)),
                           angle_min=math.radians(degrees), angle_max=math.radians(degrees),
                           angle_increment=0.0, time_increment=0.0,
                           range_min=0.75, range_max=20.0, ranges=np.linspace(20, .75, 500).tolist(),
                           intensities=[0.0] * 500)


def test_native_range_profile_at_single_bearing():
    scan = beam()
    scan.intensities[400:403] = [60.0, 80.0, 20.0]
    scan.intensities[440] = 200.0  # Isolated strong speckle cannot displace a supported cluster.
    xyz, status = project_msis_beam(scan)
    distance = scan.ranges[401]
    assert status == "accepted_candidate_only"
    assert xyz == pytest.approx((distance * math.cos(scan.angle_min),
                                 distance * math.sin(scan.angle_min), 0.0))


@pytest.mark.parametrize(("peaks", "status"), [
    ({}, "no_supported_near_peak"),
    ({399: 80.0, 400: 20.0}, "no_supported_near_peak"),
    ({399: 80.0, 400: 80.0, 401: 20.0}, "peak_maximum_tied"),
    ({399: 20.0, 400: 80.0, 401: 20.0, 435: 20.0, 436: 80.0, 437: 20.0}, "multiple_supported_peaks"),
    ({497: 20.0, 498: 80.0, 499: 20.0}, "peak_cluster_clipped"),
    ({400: float("nan")}, "invalid_native_beam"),
])
def test_refuses_ambiguous_or_unsupported_echo(peaks, status):
    scan = beam()
    for index, value in peaks.items():
        scan.intensities[index] = value
    assert project_msis_beam(scan) == (None, status)


def test_rejects_wrong_sensor_timestamp_scan_convention_and_bearing():
    scan = beam(29.0)
    assert project_msis_beam(scan) == (None, "invalid_native_bearing")
    scan = beam()
    scan.header.frame_id = "wrong"
    assert project_msis_beam(scan) == (None, "invalid_native_beam_header")
    scan = beam()
    scan.header.stamp.sec = scan.header.stamp.nanosec = 0
    assert project_msis_beam(scan) == (None, "invalid_native_beam_header")
    scan = beam()
    scan.angle_increment = 0.01
    assert project_msis_beam(scan) == (None, "invalid_native_beam_header")
    scan = beam()
    scan.ranges = scan.ranges[::-1]
    assert project_msis_beam(scan) == (None, "invalid_native_beam")


def test_scene_extrinsic_maps_zero_bearing_forward_and_positive_bearing_right():
    position, axes = sonar_mount(REPO / "stage1/scenes/robot.scn.in")
    assert position == pytest.approx((0.25, 0.0, -0.18))
    assert axes == pytest.approx(np.eye(3), abs=1e-10)


def test_cloud_keeps_original_source_stamp_and_frame_and_no_ghost_no_return():
    from sensor_msgs.msg import LaserScan

    scan = LaserScan()
    source = beam(-27.0)
    for attr in ("angle_min", "angle_max", "angle_increment", "time_increment",
                 "range_min", "range_max", "ranges", "intensities"):
        setattr(scan, attr, getattr(source, attr))
    scan.header.stamp.sec = source.header.stamp.sec
    scan.header.stamp.nanosec = source.header.stamp.nanosec
    scan.header.frame_id = source.header.frame_id
    assert beam_to_cloud(scan) == (None, "no_supported_near_peak")
    source.intensities[400:403] = [20.0, 80.0, 50.0]
    scan.intensities = source.intensities
    cloud, status = beam_to_cloud(scan)
    assert status == "accepted_candidate_only"
    assert cloud.header == scan.header
    assert cloud.header is not scan.header
    assert (cloud.height, cloud.width, cloud.point_step, cloud.row_step) == (1, 1, 12, 12)
    assert [f.name for f in cloud.fields] == ["x", "y", "z"]
    assert unpack("<fff", bytes(cloud.data)) == pytest.approx(project_msis_beam(scan)[0])
