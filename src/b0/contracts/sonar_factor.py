"""Contracts for localization sonar factor plugins."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class EchoRangeConfig:
    """Association gates used by the reference Echo range plugin."""

    half_azimuth_rad: float = 0.017453292519943295
    half_elevation_rad: float = 0.05
    range_gate_m: float = 0.11573146292585171
    max_range_m: float = 12.0
    min_intensity: float = 18.0

    def __post_init__(self) -> None:
        for name in (
            "half_azimuth_rad",
            "half_elevation_rad",
            "range_gate_m",
            "max_range_m",
        ):
            if float(getattr(self, name)) <= 0.0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True, slots=True)
class SonarRangeResidual:
    """One associated beam-to-landmark range residual."""

    beam_index: int
    landmark_id: int
    measured_range_m: float
    predicted_range_m: float
    residual_m: float
    score: float
