import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_trajectory_truth import align_2d, rpe


def test_align_2d_recovers_rigid_motion():
    ref = np.array([[0., 0.], [1., 0.], [1., 1.], [0.5, 2.], [2., -1.], [-1., 0.5]])
    ang = 0.4
    rot = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    est = ref @ rot.T + np.array([1.5, -2.0])
    aligned, ang_est = align_2d(est, ref)
    assert abs(ang_est + ang) < 1e-9
    assert np.allclose(aligned, ref, atol=1e-9)


def test_rpe_is_zero_for_matching_tracks():
    t = np.arange(0.0, 5.001, 0.1) * 1e9  # nanosecond stamps like the bag
    pos = np.column_stack((t / 1e9, 0.2 * (t / 1e9) + 0.05 * np.sin(t / 1e9)))
    assert rpe(pos, pos, t, 1.0) < 1e-12
    shifted = pos + np.array([0.3, 0.0])
    assert rpe(shifted, pos, t, 1.0) < 1e-12
    offset_track = pos + 1e-3 * ((t / 1e9) - (t / 1e9).mean())[:, None]
    assert rpe(offset_track, pos, t, 1.0) > 1e-4
