"""Canonical observation objects passed from adapters to core algorithms."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .sensor_profile import SensorProfile


@dataclass(frozen=True, slots=True)
class SonarScan:
    """One decoded sonar scan in the vehicle body FLU frame.

    Arrays have shape ``(profile.beams,)``.  ``ranges_m`` is ``nan`` for a
    beam with no valid return; ``azimuth_rad`` and ``elevation_rad`` describe
    the beam direction in body FLU (x forward, y left, z up), and ranges are
    measured from the sonar phase centre (``profile.mount_xyz_m``).
    """

    sensor_id: str
    stamp_ns: int
    frame_id: str
    ranges_m: np.ndarray
    azimuth_rad: np.ndarray
    elevation_rad: np.ndarray
    intensities: np.ndarray
    profile: SensorProfile | None = None

    def __post_init__(self) -> None:
        if not self.sensor_id or not self.frame_id:
            raise ValueError("sensor_id and frame_id are required")
        if not isinstance(self.stamp_ns, int) or self.stamp_ns < 0:
            raise ValueError("stamp_ns must be a non-negative integer")
        arrays = {
            "ranges_m": np.array(self.ranges_m, dtype=float, copy=True),
            "azimuth_rad": np.array(self.azimuth_rad, dtype=float, copy=True),
            "elevation_rad": np.array(self.elevation_rad, dtype=float, copy=True),
            "intensities": np.array(self.intensities, dtype=float, copy=True),
        }
        shape = arrays["ranges_m"].shape
        if len(shape) != 1:
            raise ValueError("SonarScan arrays must be one-dimensional")
        for name, value in arrays.items():
            if value.shape != shape:
                raise ValueError(f"{name} shape mismatch: {value.shape} != {shape}")
            if name == "ranges_m":
                if not np.isfinite(value[~np.isnan(value)]).all():
                    raise ValueError("ranges_m contains non-finite values other than nan")
            elif not np.isfinite(value).all():
                raise ValueError(f"{name} contains non-finite values")
        if np.any(arrays["ranges_m"][np.isfinite(arrays["ranges_m"])] < 0.0):
            raise ValueError("negative sonar ranges are invalid")
        if self.profile is not None and self.profile.beams is not None and shape[0] != self.profile.beams:
            raise ValueError("beam count does not match profile")
        for name, value in arrays.items():
            value.setflags(write=False)
            object.__setattr__(self, name, value)

    @property
    def valid_mask(self) -> np.ndarray:
        return np.isfinite(self.ranges_m)

    @property
    def n_beams(self) -> int:
        return int(self.ranges_m.shape[0])
