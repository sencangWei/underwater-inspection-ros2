"""Stonefish Omniscan3D dual side-scan simulation -> SonarScan adapter.

The simulated Omniscan is represented by two vertical 90-degree FLS fans at
the underside-center mount, yawed +/-45 degrees and tilted 12 degrees down.
This adapter reuses the generic FLS image decoder and mount geometry from the
Echo adapter, but supplies the Omni-specific profiles and standard topics.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from b0.contracts import SensorProfile, SonarScan

from .echo_adapter import decode_echo_message
from .sonar_layout_config import BODY_FRAME_ID, load_profile, scan_topic_for, sensor_profile

OMNISCAN_SIDES = ("port", "stbd")
OMNI_BODY_FRAME_ID = BODY_FRAME_ID
OMNISCAN_LAYOUT_PROFILE = "echo_omniscan3d"


def _omni_spec(side: str) -> dict:
    for spec in load_profile(OMNISCAN_LAYOUT_PROFILE)["sensors"]:
        if spec["sensor_id"] == f"omniscan3d_{side}":
            return spec
    raise ValueError(f"no omniscan3d sensor for side {side!r}")


OMNISCAN3D_TOPICS = tuple(_omni_spec(side)["topic"] for side in OMNISCAN_SIDES)
OMNISCAN3D_SCAN_TOPICS = tuple(
    scan_topic_for(f"omniscan3d_{side}") for side in OMNISCAN_SIDES)


def omni_profile(side: str) -> SensorProfile:
    """Return the canonical profile for one simulated Omniscan3D side."""
    side = str(side).lower()
    if side not in OMNISCAN_SIDES:
        raise ValueError("side must be port or stbd")
    return sensor_profile(f"omniscan3d_{side}")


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
