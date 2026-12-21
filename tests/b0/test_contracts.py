import numpy as np
import pytest

from b0.contracts import EchoRangeConfig, SensorProfile, SonarScan


def test_sensor_profile_validates_and_has_stable_fields():
    profile = SensorProfile(
        sensor_id="echo",
        sensor_type="sonar",
        topic="/echo/image",
        frame_id="b0_base_link_frd",
        beams=256,
        bins=256,
        rate_hz=10.0,
        horizontal_fov_rad=2.0,
        vertical_fov_rad=0.02,
        range_min_m=0.2,
        range_max_m=30.0,
        mount_xyz_m=(0.24, 0.0, -0.04),
    )
    assert profile.beams == 256
    with pytest.raises(ValueError):
        SensorProfile(
            sensor_id="bad", sensor_type="sonar", topic="/x", frame_id="f",
            range_min_m=2.0, range_max_m=1.0,
        )


def test_sonar_scan_copies_and_validates_arrays():
    ranges = np.array([1.0, np.nan, 3.0])
    scan = SonarScan(
        sensor_id="echo",
        stamp_ns=123,
        frame_id="b0_base_link_frd",
        ranges_m=ranges,
        azimuth_rad=np.zeros(3),
        elevation_rad=np.zeros(3),
        intensities=np.array([20.0, 0.0, 30.0]),
    )
    ranges[0] = 99.0
    assert scan.ranges_m[0] == 1.0
    assert scan.valid_mask.tolist() == [True, False, True]
    with pytest.raises(ValueError):
        SonarScan(
            sensor_id="echo", stamp_ns=1, frame_id="f",
            ranges_m=np.ones(2), azimuth_rad=np.ones(3),
            elevation_rad=np.zeros(2), intensities=np.ones(2),
        )
    with pytest.raises(ValueError):
        EchoRangeConfig(range_gate_m=0.0)
