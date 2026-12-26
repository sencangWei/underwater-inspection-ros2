import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from b0.mapping.volume import CertifiedSpace, OCCUPIED, Volume
from b0.navigation.planner3d import Planner3D
from b0.navigation.planner3d_fast import FastPlanner3D


def _wall_volume():
    voxels = np.zeros((60, 30, 50), dtype=np.int8)  # 0.1 m: x 6, y 3, z 5
    voxels[35:36, :, 8:18] = OCCUPIED
    return Volume(voxels, [0.0, 0.0, 0.0], 0.1, "local_ned")


def test_fast_planner_matches_baseline_and_certifies_path():
    volume = _wall_volume()
    base = Planner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5,
                     max_slope=1.0)
    fast = FastPlanner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5,
                         max_slope=1.0)
    p0 = base.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0))
    p1 = fast.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0))
    assert len(p0) >= 2 and len(p1) >= 2
    assert abs(sum(math.dist(a, b) for a, b in zip(p0, p0[1:])) -
               sum(math.dist(a, b) for a, b in zip(p1, p1[1:]))) < 0.2
    cert = CertifiedSpace(volume, 0.55)
    for a, b in zip(p1, p1[1:]):
        assert cert.edge_free(a, b)
        horiz = math.hypot(b[0] - a[0], b[1] - a[1])
        assert abs(b[2] - a[2]) <= 1.0 * horiz + 1e-6


def test_fast_planner_empty_when_goal_not_safe():
    volume = _wall_volume()
    planner = FastPlanner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5)
    assert planner.plan((0.9, 1.5, 1.0), (3.5, 1.5, 1.0)) == []


def test_fast_planner_respects_dynamic_blocked_columns():
    volume = _wall_volume()
    planner = FastPlanner3D(volume, 0.55, preferred_depth=1.0, z_min=0.5, z_max=3.5,
                            max_slope=1.0)
    assert planner.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0))
    blocked = np.zeros(planner.safe.shape[:2], dtype=bool)
    blocked[45:, :] = True
    planner.dynamic_blocked = blocked
    assert planner.plan((0.9, 1.5, 1.0), (5.1, 1.5, 1.0)) == []
