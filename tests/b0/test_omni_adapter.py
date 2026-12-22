import numpy as np

from b0.adapters.sim_stonefish.omni_adapter import (
    OMNISCAN3D_SCAN_TOPICS,
    OMNISCAN3D_TOPICS,
    decode_omni_image,
    omni_profiles,
)


def test_omni_profiles_match_dual_vertical_fan_layout():
    profiles = omni_profiles()
    assert set(profiles) == {"port", "stbd"}
    for side, profile in profiles.items():
        assert profile.sensor_id == f"omniscan3d_{side}"
        assert profile.topic == (
            f"/bluerov2/omniscan3d/{side}/image")
        assert profile.beams == 128 and profile.bins == 256
        assert profile.mount_xyz_m == (0.0, 0.0, -0.22)
        assert profile.horizontal_fov_rad == np.deg2rad(90.0)
        assert profile.vertical_fov_rad == np.deg2rad(0.8)


def test_decode_omni_image_produces_standard_scan():
    image = np.zeros((256, 128), dtype=np.uint8)
    image[128, :] = 180
    scan = decode_omni_image(image, stamp_ns=123_000_000, side="port")
    assert scan.sensor_id == "omniscan3d_port"
    assert scan.stamp_ns == 123_000_000
    assert scan.ranges_m.shape == (128,)
    assert scan.valid_mask.sum() == 128
    assert np.all(np.isfinite(scan.azimuth_rad))
    assert np.all(np.isfinite(scan.elevation_rad))
    assert OMNISCAN3D_TOPICS == (
        "/bluerov2/omniscan3d/port/image",
        "/bluerov2/omniscan3d/stbd/image")
    assert OMNISCAN3D_SCAN_TOPICS == (
        "/b0/sensors/sonar/omniscan3d_port/scan",
        "/b0/sensors/sonar/omniscan3d_stbd/scan")
