from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from contour_multiview_reference import TASK_SECONDS, reference, within_corridor


def test_complementary_route_clearance_and_viewpoints():
    anchor = np.array([-5.15, 0., 2.50, 0.])
    times = np.linspace(0., TASK_SECONDS, 1101)
    poses = np.array([reference(anchor, t) for t in times])
    assert np.allclose(poses[0], anchor)
    assert 1.79 < poses[:, 2].min() < 1.83
    assert 3.04 < poses[:, 2].max() < 3.08
    assert poses[:, 0].max() > -2.02
    assert all(within_corridor(anchor, p) for p in poses)
    # Use surveyed bounds for this preflight path test, never for feedback.
    aabb = np.array([[-3.55, -3.15], [-2.45, -2.05]])
    xy = poses[:, :2]
    clearance = np.linalg.norm(np.maximum(np.maximum(aabb[0]-xy, xy-aabb[1]), 0.), axis=1)
    assert clearance.min() >= .82
    assert (np.linalg.norm(xy - [-1.3, 0.], axis=1)-.75).min() > .74
    velocity = np.diff(poses[:, :3], axis=0)/np.diff(times)[:, None]
    assert np.linalg.norm(velocity[:, :2], axis=1).max() <= .14
    assert np.abs(velocity[:, 2]).max() <= .13


def test_guard_uses_local_anchor_and_rejects_departures():
    anchor = np.array([3., 5., 2.51, np.pi/2])
    pose = reference(anchor, TASK_SECONDS)
    assert within_corridor(anchor, pose)
    assert not within_corridor(anchor, pose + [0, .48, 0, 0])
    assert not within_corridor(anchor, pose + [.6, 0, 0, 0])
    assert not within_corridor(anchor, pose + [0, 0, .5, 0])
