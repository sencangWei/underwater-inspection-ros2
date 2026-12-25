"""Core mapping/navigation planning volume and joint 3-D planner tests."""

import numpy as np
import pytest

from b0.mapping.volume import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume
from b0.navigation.planner3d import Planner3D


def _volume(shape=(40, 30, 20), step=0.1, start_origin=(-1.0, -1.0, 1.5)):
    return Volume(np.full(shape, FREE, dtype=np.int8), start_origin, step, "local_ned")


def test_certified_space_plans_and_treats_unknown_as_blocked():
    volume = _volume()
    space = CertifiedSpace(volume, 0.25)
    start, goal = (-0.5, 0.2, 2.4), (2.0, 0.2, 2.4)
    path = space.plan(start, goal, fixed_depth=True)
    assert path[0] == pytest.approx(start)
    assert path[-1] == pytest.approx(goal)
    assert all(space.edge_free(a, b) for a, b in zip(path, path[1:]))

    blocked = volume.voxels
    blocked[20, :, :] = UNKNOWN
    blocked_space = CertifiedSpace(volume, 0.25)
    assert blocked_space.plan(start, goal, fixed_depth=True) == []


def test_certified_space_rejects_tight_clearance():
    spaced = _volume(shape=(20, 20, 20))
    spaced.voxels[:, :, :] = OCCUPIED
    spaced.voxels[5:15, 5:15, 5:15] = FREE
    space = CertifiedSpace(spaced, 0.45)
    assert not space.contains(tuple(spaced.center((10, 10, 10))))
    assert CertifiedSpace(spaced, 0.2).contains(tuple(spaced.center((10, 10, 10))))


def test_planner3d_returns_certified_3d_path_and_respects_dynamic_mask():
    volume = _volume(shape=(50, 40, 25))
    planner = Planner3D(volume, 0.25, preferred_depth=2.4, z_min=1.8, z_max=3.0)
    start, goal = (-0.5, 0.3, 2.4), (2.4, 0.3, 2.4)
    path = planner.plan(start, goal)
    assert len(path) >= 2
    assert all(planner.cert.edge_free(a, b) for a, b in zip(path, path[1:]))
    assert path[0] == pytest.approx(tuple(planner._center(planner._nearest_safe(start)[0])))
    assert path[-1] == pytest.approx(tuple(planner._center(planner._nearest_safe(goal)[0])))

    dynamic = np.zeros(planner.shape[:2], dtype=bool)
    dynamic[25, :] = True
    planner.dynamic_blocked = dynamic
    assert planner.plan(start, goal) == []
