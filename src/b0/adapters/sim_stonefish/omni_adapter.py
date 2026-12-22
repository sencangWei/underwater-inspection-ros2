"""Stonefish Omniscan3D dual side-scan simulation -> SonarScan adapter.

The simulated Omniscan is represented by two vertical 90-degree FLS fans at
the underside-center mount, yawed +/-45 degrees and tilted 12 degrees down.
This adapter reuses the generic FLS image decoder and mount geometry from the
Echo adapter, but supplies the Omni-specific profiles and standard topics.
"""

from __future__ import annotations

from math import cos, pi, radians, sin
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from b0.contracts import SensorProfile, SonarScan

from .echo_adapter import decode_echo_message

OMNISCAN3D_TOPICS = (
    "/bluerov2/omniscan3d/port/image",
    "/bluerov2/omniscan3d/stbd/image",
)
OMNISCAN3D_SCAN_TOPICS = (
    "/b0/sensors/sonar/omniscan3d_port/scan",
    "/b0/sensors/sonar/omniscan3d_stbd/scan",
)
OMNISCAN_SIDES = ("port", "stbd")
OMNI_BODY_FRAME_ID = "b0_base_link_frd"
OMNI_MOUNT_XYZ_BODY = (0.0, 0.0, -0.22)


def _side_rpy(side: str) -> tuple[float, float, float]:
    if side == "port":
        lateral = -1.0
    elif side == "stbd":
        lateral = 1.0
    else:
        raise ValueError("side must be port or stbd")
    yaw = radians(45.0)
    tilt = radians(12.0)
    horizontal = np.array([sin(yaw), lateral * cos(yaw), 0.0])
    boresight = cos(tilt) * horizontal + sin(tilt) * np.array([0.0, 0.0, 1.0])
    boresight /= np.linalg.norm(boresight)
    up = np.array([0.0, 0.0, -1.0])
    x_axis = up - np.dot(up, boresight) * boresight
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(boresight, x_axis)
    rotation = np.column_stack([x_axis, y_axis, boresight])
    euler = Rotation.from_matrix(rotation).as_euler("xyz")
    return tuple(0.0 if abs(float(v)) < 1e-12 else float(v) for v in euler)


def omni_profile(side: str) -> SensorProfile:
    """Return the canonical profile for one simulated Omniscan3D side."""
    side = str(side).lower()
    if side not in OMNISCAN_SIDES:
        raise ValueError("side must be port or stbd")
    index = OMNISCAN_SIDES.index(side)
    return SensorProfile(
        sensor_id=f"omniscan3d_{side}",
        sensor_type="sonar",
        topic=OMNISCAN3D_TOPICS[index],
        frame_id=OMNI_BODY_FRAME_ID,
        source_frame_id=f"bluerov2/omniscan3d_{side}",
        beams=128,
        bins=256,
        rate_hz=10.0,
        horizontal_fov_rad=radians(90.0),
        vertical_fov_rad=radians(0.8),
        range_min_m=0.5,
        range_max_m=30.0,
        mount_xyz_m=OMNI_MOUNT_XYZ_BODY,
        mount_rpy_rad=_side_rpy(side),
        hardware_vertical_fov_rad=None,
        hardware_rate_hz=20.0,
    )


def omni_profiles() -> dict[str, SensorProfile]:
    return {side: omni_profile(side) for side in OMNISCAN_SIDES}


def decode_omni_image(
    image: np.ndarray,
    *,
    stamp_ns: int,
    side: str,
    min_peak: float = 18.0,
) -> SonarScan:
    profile = omni_profile(side)
    return decode_echo_message(
        _ImageLike(image, stamp_ns), profile=profile, min_peak=min_peak)


def decode_omni_message(
    msg: Any,
    *,
    side: str,
    min_peak: float = 18.0,
) -> SonarScan:
    return decode_echo_message(msg, profile=omni_profile(side), min_peak=min_peak)


class _ImageLike:
    """Minimal ROS-Image-like wrapper for tests using a raw numpy array."""

    def __init__(self, image: np.ndarray, stamp_ns: int):
        self.encoding = "mono8"
        self.width, self.height = int(image.shape[1]), int(image.shape[0])
        self.step = self.width
        self.data = np.asarray(image, dtype=np.uint8).tobytes()
        self.header = type(
            "Header", (), {"stamp": type(
                "Stamp", (), {
                    "sec": int(stamp_ns) // 1_000_000_000,
                    "nanosec": int(stamp_ns) % 1_000_000_000,
                })()})()


__all__ = [
    "OMNISCAN3D_SCAN_TOPICS",
    "OMNISCAN3D_TOPICS",
    "OMNISCAN_SIDES",
    "decode_omni_image",
    "decode_omni_message",
    "omni_profile",
    "omni_profiles",
]
