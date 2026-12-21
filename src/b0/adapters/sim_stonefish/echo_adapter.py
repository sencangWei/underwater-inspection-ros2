"""Stonefish Echo FLS image -> canonical SonarScan adapter.

This is the first vertical-slice adapter.  It owns Echo-specific layout,
image decoding and mount geometry; the core layers only see SensorProfile and
SonarScan from b0.contracts.
"""

from __future__ import annotations

from math import atan2, ceil, floor, hypot, pi, radians
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from b0.contracts import SensorProfile, SonarScan

ECHO_BODY_FRAME_ID = "b0_base_link_frd"
ECHO_SOURCE_FRAME_ID = "bluerov2/optical_acoustic_fls"
_ECHO_FLIP = np.diag([1.0, -1.0, -1.0])
_ECHO_MOUNT_RPY = (pi / 2.0, 0.0, pi / 2.0)
_ECHO_MOUNT_XYZ_BODY = (0.24, 0.0, -0.04)


def echo_profile() -> SensorProfile:
    """Return the current simulated Echo profile."""

    return SensorProfile(
        sensor_id="echo",
        sensor_type="sonar",
        topic="/bluerov2/optical_acoustic_fls/image",
        frame_id=ECHO_BODY_FRAME_ID,
        source_frame_id=ECHO_SOURCE_FRAME_ID,
        beams=256,
        bins=256,
        rate_hz=10.0,
        horizontal_fov_rad=radians(120.0),
        vertical_fov_rad=radians(1.0),
        range_min_m=0.2,
        range_max_m=30.0,
        mount_xyz_m=_ECHO_MOUNT_XYZ_BODY,
        mount_rpy_rad=_ECHO_MOUNT_RPY,
        hardware_vertical_fov_rad=radians(20.0),
        hardware_rate_hz=25.0,
    )


def _fan_directions(beams: int, horizontal_fov_rad: float) -> np.ndarray:
    """Match the Stonefish FLS fan projection used by the legacy decoder."""
    views = int(ceil(horizontal_fov_rad / radians(20.0)))
    width = int(floor(beams / views + 0.5))
    widths = [width] * (views - 1) + [beams - width * (views - 1)]
    wide = max(widths)
    half = horizontal_fov_rad * wide / beams / 2.0
    edge = -horizontal_fov_rad / 2.0
    angles: list[float] = []
    for n in widths:
        positions = (np.arange(n, dtype=float) + 0.5) * 2.0 / wide - 1.0
        angles.extend((edge + half + np.arctan(positions * np.tan(half))).tolist())
        edge += horizontal_fov_rad * n / beams
    a = np.asarray(angles, dtype=float)
    return np.column_stack((np.sin(a), np.zeros(beams, dtype=float), np.cos(a)))


def echo_body_directions(profile: SensorProfile | None = None) -> np.ndarray:
    """Return unit beam directions in body FRD, shape ``(profile.beams, 3)``."""
    profile = echo_profile() if profile is None else profile
    if profile.beams is None or profile.horizontal_fov_rad is None:
        raise ValueError("Echo profile requires beams and horizontal_fov_rad")
    local = _fan_directions(profile.beams, profile.horizontal_fov_rad)
    flip = Rotation.from_matrix(_ECHO_FLIP)
    mount_rotation = flip * Rotation.from_euler("xyz", profile.mount_rpy_rad)
    return local @ mount_rotation.as_matrix().T


def decode_echo_image(
    image: np.ndarray,
    *,
    stamp_ns: int,
    profile: SensorProfile | None = None,
    min_peak: float = 18.0,
) -> SonarScan:
    """Decode one Stonefish Echo image into a canonical ``SonarScan``.

    ``image`` is the 2-D uint8 intensity array with shape
    ``(profile.bins, profile.beams)``.  Echo-specific range/bin semantics stay
    in this adapter; invalid or weak beams become ``nan`` ranges.
    """
    profile = echo_profile() if profile is None else profile
    if profile.beams is None or profile.bins is None:
        raise ValueError("Echo profile requires beams and bins")
    if (profile.range_min_m is None or profile.range_max_m is None
            or profile.horizontal_fov_rad is None):
        raise ValueError("Echo profile requires range and horizontal_fov_rad")
    arr = np.asarray(image)
    if arr.ndim != 2 or arr.shape != (profile.bins, profile.beams):
        raise ValueError(
            f"expected image shape {(profile.bins, profile.beams)}, got {arr.shape}")
    if arr.dtype != np.uint8:
        if np.any(arr < 0) or np.any(arr > 255):
            raise ValueError("Echo image values must be uint8 intensity")
        arr = arr.astype(np.uint8, copy=False)

    peak_row = arr.argmax(axis=0)
    strengths = arr[peak_row, np.arange(profile.beams)].astype(float)
    bin_m = (profile.range_max_m - profile.range_min_m) / float(profile.bins)
    ranges = profile.range_min_m + (profile.bins - 1 - peak_row + 0.5) * bin_m
    valid = (
        (strengths >= min_peak)
        & (ranges >= profile.range_min_m)
        & (ranges <= profile.range_max_m)
    )
    ranges = np.where(valid, ranges, np.nan)

    directions = echo_body_directions(profile)
    azimuth = np.arctan2(directions[:, 1], directions[:, 0])
    elevation = np.arctan2(directions[:, 2], np.hypot(directions[:, 0], directions[:, 1]))
    return SonarScan(
        sensor_id=profile.sensor_id,
        stamp_ns=int(stamp_ns),
        frame_id=profile.frame_id,
        ranges_m=ranges,
        azimuth_rad=azimuth,
        elevation_rad=elevation,
        intensities=strengths,
        profile=profile,
    )


def decode_echo_message(
    msg: Any,
    *,
    profile: SensorProfile | None = None,
    min_peak: float = 18.0,
) -> SonarScan:
    """Decode a ROS ``sensor_msgs/Image``-like message without ROS imports."""
    profile = echo_profile() if profile is None else profile
    if profile.beams is None or profile.bins is None:
        raise ValueError("Echo profile requires beams and bins")
    encoding = getattr(msg, "encoding", None)
    if encoding not in ("mono8", "8UC1"):
        raise ValueError(f"unsupported Echo image encoding: {encoding!r}")
    if (int(msg.width), int(msg.height)) != (profile.beams, profile.bins):
        raise ValueError("Echo message dimensions do not match profile")
    step = int(msg.step)
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if step < profile.beams or data.size < profile.bins * step:
        raise ValueError("invalid Echo image buffer")
    image = data.reshape(profile.bins, step)[:, :profile.beams]
    stamp = msg.header.stamp
    stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return decode_echo_image(image, stamp_ns=stamp_ns, profile=profile, min_peak=min_peak)
