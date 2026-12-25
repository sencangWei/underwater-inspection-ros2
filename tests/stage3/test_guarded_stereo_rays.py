from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from guarded_stereo_rays import RayGrid


def cell(grid, point, **profile):
    return grid.volume(**profile)[tuple(grid.ijk(np.array(point)))]


def test_near_hit_rejects_farther_ray_without_voting_on_its_prefix():
    grid = RayGrid((0., 0., 0.), (2., 2., 1.))
    center = np.array([.05, .05, .05])
    grid.add_hits(np.array([[.65, .05, .05]]))
    directions = np.array([[1., 0., 0.], [1., 0., 0.]])
    limits = np.array([1.5, 0.])  # conflicting ray plus no return
    allowed, keys = grid.prefixes(center, directions, limits, veto=grid.guard)
    assert allowed.tolist() == [False, False]
    assert not keys.size
    grid.add_free(keys, 0, center[None, :], np.array([0]), repeated=True)
    assert not grid.free.any() and (grid.first_observer == -1).all()
    assert cell(grid, (.35, .05, .05), guarded=True) == -1
    assert cell(grid, (.65, .05, .05), guarded=True) == 1
    assert cell(grid, (1.25, .05, .05), guarded=True) == -1


def test_distinct_view_can_confirm_free_but_close_or_early_votes_cannot():
    grid = RayGrid((0., 0., 0.), (2., 1., 1.))
    centers = np.array([[.05, .05, .05], [.25, .25, .05],
                        [.06, .06, .05], [.25, .25, .05]])
    ticks = np.array([0, 200_000_000, 900_000_000, 1_000_000_000])
    point = np.array([1.05, .05, .05])
    for i, center in enumerate(centers):
        direction = (point - center)[None, :]
        allowed, keys = grid.prefixes(center, direction, np.array([1.25]), veto=grid.guard)
        assert allowed.tolist() == [True]
        grid.add_free(keys, i, centers, ticks, repeated=True)
        assert cell(grid, point, guarded=True) == (0 if i == 3 else -1)
    assert cell(grid, (1.65, .05, .05), guarded=True) == -1
    assert cell(grid, point, hits_only=True) == -1


def test_later_hit_wins_over_existing_free_and_guards_neighbors():
    grid = RayGrid((0., 0., 0.), (2., 1., 1.))
    center = np.array([.05, .05, .05])
    _, keys = grid.prefixes(center, np.array([[1., 0., 0.]]), np.array([1.2]))
    grid.add_free(keys, 0, center[None, :], np.array([0]), repeated=False)
    hit = (.65, .05, .05)
    neighbor = (.75, .05, .05)
    assert cell(grid, hit, guarded=True) == cell(grid, neighbor, guarded=True) == 0
    grid.add_hits(np.array([hit]))
    assert cell(grid, hit, guarded=True) == 1
    assert cell(grid, neighbor, guarded=True) == -1
    assert cell(grid, (.95, .05, .05), guarded=True) == 0
