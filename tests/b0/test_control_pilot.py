"""Canonical B0 pilot node source lives in b0.adapters.ros2."""

from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
CANONICAL = ROOT / "src" / "b0" / "adapters" / "ros2" / "pilot.py"
FROZEN = ROOT / "evidence" / "phase2" / "stage2-acceptance-20261208" / "pilot.py"


def test_canonical_pilot_matches_frozen_stage2_snapshot():
    assert CANONICAL.is_file()
    assert CANONICAL.read_bytes() == FROZEN.read_bytes()


def test_canonical_pilot_exposes_reference_and_recovery_contract():
    pytest.importorskip("rclpy")
    pytest.importorskip("stonefish_control")
    sys.path.insert(0, str(CANONICAL.parent))
    try:
        import pilot
    finally:
        sys.path.remove(str(CANONICAL.parent))
    assert hasattr(pilot, "Pilot") and callable(pilot.reference)
    assert pilot.DEPTH_AGE_NS == 300_000_000
    assert pilot.POSE_AGE_NS == 350_000_000
    assert pilot.reference(np.array([0.0, 0.0, 2.5, 0.0]), 0.0).shape == (4,)
