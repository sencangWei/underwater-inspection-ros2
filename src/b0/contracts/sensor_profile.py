"""Sensor capability and mount description.

Profiles describe what a sensor can provide and how it is mounted.  They do
not contain driver code or algorithm-specific tuning.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite


Tuple3 = tuple[float, float, float]


def _finite_tuple3(value: Tuple3, name: str) -> None:
    if len(value) != 3 or not all(isfinite(float(v)) for v in value):
        raise ValueError(f"{name} must contain three finite numbers")


@dataclass(frozen=True, slots=True)
class SensorProfile:
    """Immutable description of one simulated or real sensor.

    ``mount_xyz_m`` is the phase-centre position in the vehicle body FLU
    frame (x forward, y left, z up), the same gauge as stage3 odometry.  Beam
    directions in :class:`b0.contracts.SonarScan` are expressed in that same
    body FLU frame.  ``mount_rpy_rad`` is the adapter mount rotation in that
    frame (scipy euler ``xyz``), applied to the sensor-local beam directions.
    """

    sensor_id: str
    sensor_type: str
    topic: str
    frame_id: str
    source_frame_id: str | None = None
    beams: int | None = None
    bins: int | None = None
    rate_hz: float | None = None
    horizontal_fov_rad: float | None = None
    vertical_fov_rad: float | None = None
    range_min_m: float | None = None
    range_max_m: float | None = None
    mount_xyz_m: Tuple3 = (0.0, 0.0, 0.0)
    mount_rpy_rad: Tuple3 = (0.0, 0.0, 0.0)
    hardware_vertical_fov_rad: float | None = None
    hardware_rate_hz: float | None = None

    def __post_init__(self) -> None:
        if not self.sensor_id or not self.sensor_type or not self.topic or not self.frame_id:
            raise ValueError("sensor_id, sensor_type, topic and frame_id are required")
        for name in ("beams", "bins"):
            value = getattr(self, name)
            if value is not None and (not isinstance(value, int) or value <= 0):
                raise ValueError(f"{name} must be a positive integer")
        for name in (
            "rate_hz",
            "horizontal_fov_rad",
            "vertical_fov_rad",
            "range_min_m",
            "range_max_m",
            "hardware_vertical_fov_rad",
            "hardware_rate_hz",
        ):
            value = getattr(self, name)
            if value is not None and (not isfinite(float(value)) or float(value) <= 0.0):
                raise ValueError(f"{name} must be positive and finite")
        if (self.range_min_m is not None and self.range_max_m is not None
                and self.range_max_m <= self.range_min_m):
            raise ValueError("range_max_m must exceed range_min_m")
        _finite_tuple3(self.mount_xyz_m, "mount_xyz_m")
        _finite_tuple3(self.mount_rpy_rad, "mount_rpy_rad")
