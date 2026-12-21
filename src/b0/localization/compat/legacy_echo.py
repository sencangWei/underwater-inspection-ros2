"""Translate canonical Echo scans into the measurements of the legacy path.

The existing native Echo SonarError subscriber samples every ``stride``-th
beam (default 8), ignores weak returns, limits range, and passes
``(range_m, heading_rad)`` to SVIn2.  This module exposes the same view from a
canonical ``SonarScan`` so the vertical slice can be compared with the legacy
C++ path without changing it.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite

from b0.contracts import SonarScan


@dataclass(frozen=True, slots=True)
class LegacyEchoMeasurement:
    beam_index: int
    range_m: float
    heading_rad: float


def to_legacy_echo_measurements(
    scan: SonarScan,
    *,
    stride: int = 8,
    min_intensity: float = 18.0,
    max_range_m: float = 12.0,
) -> tuple[LegacyEchoMeasurement, ...]:
    """Return legacy Echo ``(range, heading)`` measurements from a scan."""
    if stride <= 0:
        raise ValueError("stride must be positive")
    profile = scan.profile
    range_min = profile.range_min_m if profile is not None and profile.range_min_m is not None else 0.0
    result: list[LegacyEchoMeasurement] = []
    for beam_index in range(0, scan.n_beams, stride):
        range_m = float(scan.ranges_m[beam_index])
        if not isfinite(range_m) or range_m < range_min or range_m > max_range_m:
            continue
        if float(scan.intensities[beam_index]) < min_intensity:
            continue
        result.append(LegacyEchoMeasurement(
            beam_index=beam_index,
            range_m=range_m,
            heading_rad=float(scan.azimuth_rad[beam_index]),
        ))
    return tuple(result)
