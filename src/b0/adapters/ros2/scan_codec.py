"""Convert between canonical ``b0.contracts.SonarScan`` and ``b0_msgs/SonarScan``."""

from __future__ import annotations

import numpy as np

from b0.contracts import SensorProfile, SonarScan


def _optional_float(value: float | None) -> float:
    return 0.0 if value is None else float(value)


def to_ros_message(scan: SonarScan):
    """Convert canonical ``SonarScan`` into ``b0_msgs/SonarScan``."""
    from b0_msgs.msg import SensorProfile as RosSensorProfile
    from b0_msgs.msg import SonarScan as RosSonarScan

    if scan.profile is None:
        raise ValueError("publishing SonarScan requires a SensorProfile")
    profile = scan.profile
    msg = RosSonarScan()
    msg.header.stamp.sec = scan.stamp_ns // 1_000_000_000
    msg.header.stamp.nanosec = scan.stamp_ns % 1_000_000_000
    msg.header.frame_id = scan.frame_id
    p = RosSensorProfile()
    p.sensor_id = profile.sensor_id
    p.sensor_type = profile.sensor_type
    p.topic = profile.topic
    p.frame_id = profile.frame_id
    p.source_frame_id = profile.source_frame_id or ""
    p.beams = int(profile.beams or 0)
    p.bins = int(profile.bins or 0)
    p.rate_hz = _optional_float(profile.rate_hz)
    p.horizontal_fov_rad = _optional_float(profile.horizontal_fov_rad)
    p.vertical_fov_rad = _optional_float(profile.vertical_fov_rad)
    p.range_min_m = _optional_float(profile.range_min_m)
    p.range_max_m = _optional_float(profile.range_max_m)
    p.mount_xyz_m = [float(v) for v in profile.mount_xyz_m]
    p.mount_rpy_rad = [float(v) for v in profile.mount_rpy_rad]
    p.hardware_vertical_fov_rad = _optional_float(profile.hardware_vertical_fov_rad)
    p.hardware_rate_hz = _optional_float(profile.hardware_rate_hz)
    msg.profile = p
    msg.ranges_m = scan.ranges_m.astype(np.float32).tolist()
    msg.azimuth_rad = scan.azimuth_rad.astype(np.float32).tolist()
    msg.elevation_rad = scan.elevation_rad.astype(np.float32).tolist()
    msg.intensities = scan.intensities.astype(np.float32).tolist()
    return msg


def from_ros_message(msg) -> SonarScan:
    """Convert ``b0_msgs/SonarScan`` back into canonical ``SonarScan``."""
    p = msg.profile
    profile = SensorProfile(
        sensor_id=p.sensor_id,
        sensor_type=p.sensor_type,
        topic=p.topic,
        frame_id=p.frame_id,
        source_frame_id=p.source_frame_id or None,
        beams=int(p.beams) or None,
        bins=int(p.bins) or None,
        rate_hz=float(p.rate_hz) or None,
        horizontal_fov_rad=float(p.horizontal_fov_rad) or None,
        vertical_fov_rad=float(p.vertical_fov_rad) or None,
        range_min_m=float(p.range_min_m) or None,
        range_max_m=float(p.range_max_m) or None,
        mount_xyz_m=tuple(float(v) for v in p.mount_xyz_m),
        mount_rpy_rad=tuple(float(v) for v in p.mount_rpy_rad),
        hardware_vertical_fov_rad=float(p.hardware_vertical_fov_rad) or None,
        hardware_rate_hz=float(p.hardware_rate_hz) or None,
    )
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    return SonarScan(
        sensor_id=profile.sensor_id,
        stamp_ns=stamp_ns,
        frame_id=msg.header.frame_id,
        ranges_m=np.asarray(msg.ranges_m, dtype=float),
        azimuth_rad=np.asarray(msg.azimuth_rad, dtype=float),
        elevation_rad=np.asarray(msg.elevation_rad, dtype=float),
        intensities=np.asarray(msg.intensities, dtype=float),
        profile=profile,
    )
