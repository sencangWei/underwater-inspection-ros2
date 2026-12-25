import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage4"))
from planner3d import Planner3D
from volume_planner import CertifiedSpace, OCCUPIED, Volume


def _wall_volume():
    voxels = np.zeros((60, 30, 50), dtype=np.int8)  # 0.1 m: x 6, y 3, z 5
    voxels[35:36, :, 8:18] = OCCUPIED  # wall spanning depth 0.8-1.8 at x=3.5
    return Volume(voxels, [0.0, 0.0, 0.0], 0.1, "local_ned")


def test_planner3d_dips_under_a_wall_blocking_the_preferred_depth():
    volume = _wall_volume()
    planner = Planner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5,
                        max_slope=1.0)
    path = planner.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0))
    assert len(path) >= 2
    assert all(isinstance(q, tuple) and len(q) == 3 for q in path)
    assert max(q[2] for q in path) > 2.4
    cert = CertifiedSpace(volume, 0.55)
    for a, b in zip(path, path[1:]):
        assert cert.edge_free(a, b)
        horiz = math.hypot(b[0] - a[0], b[1] - a[1])
        assert abs(b[2] - a[2]) <= 1.0 * horiz + 1e-6


def test_planner3d_returns_empty_when_goal_is_not_safe():
    volume = _wall_volume()
    planner = Planner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5)
    assert planner.plan((0.9, 1.5, 1.0), (3.5, 1.5, 1.0)) == []


def test_planner3d_respects_dynamic_blocked_columns():
    volume = _wall_volume()
    planner = Planner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5,
                        max_slope=1.0)
    assert planner.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0))
    blocked = np.zeros(planner.safe.shape[:2], dtype=bool)
    blocked[45:, :] = True  # live slab obstacle column blocks the goal side
    planner.dynamic_blocked = blocked
    assert planner.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0)) == []
