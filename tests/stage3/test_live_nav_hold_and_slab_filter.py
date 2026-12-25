import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))

_path = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False)
json.dump({'path_xy': [[0., 0.], [1., 0.], [2., 0.]]}, _path)
_path.close()
os.environ['STAGE3_LIVE_NAV_PATH'] = _path.name
os.environ['STAGE3_LIVE_NAV_PLANNER'] = 'nav2'
os.environ['STAGE3_LIVE_NAV_REPLAN'] = '1'
os.environ.pop('STAGE3_LIVE_NAV_BASE_MAP', None)

import live_opti_acoustic_nav_route as route  # noqa: E402
from slab_filter import (  # noqa: E402
    confirm_slab_mask, filter_slab_mask, project_leaf_counts,
    project_leaf_max_metric, radius_outlier_filter,
)


class _Controller:
    def __init__(self):
        self.resets = 0

    def reset(self):
        self.resets += 1


class _Node:
    def __init__(self):
        self.events = []
        self.position = _Controller()

    def report(self, name, **data):
        self.events.append((name, data))


def _reset_route():
    route.NO_PATH = False
    route.PLAN_STAGE = [(0., 0.), (1., 0.), (2., 0.)]
    route.PLAN_Z_STAGE = [-2.1, -2.1, -2.1]
    route.LAST_LOCAL_Z = 2.1
    route.HOLD_LOCAL = None
    route.GOAL_HOLD_LOCAL = None
    route.LAST_GOAL_HOLD_RESET_S = None
    route.CURRENT_STAGE = (0.5, -0.0)
    route.CURRENT_LOCAL = (0.5, 0.0, 0.3)
    route.NODE = _Node()


def test_no_path_locks_fixed_pose_current_yaw_and_depth():
    _reset_route()
    route.NO_PATH = True
    anchor = np.array([0., 0., 2.5, 0.4])
    hold = route.reference(anchor, 10.)
    np.testing.assert_allclose(hold, [0.5, 0.0, 2.1, 0.3])
    assert any(name == 'nav_plan_hold' for name, _ in route.NODE.events)
    assert route.NODE.position.resets == 1

    # Drift during the stop must not move the hold setpoint.
    route.CURRENT_STAGE = (0.58, 0.03)
    route.CURRENT_LOCAL = (0.58, -0.03, 0.45)
    np.testing.assert_allclose(route.reference(anchor, 11.), hold)
    assert route.NODE.position.resets == 1

    # A new path unlocks the hold and resumes path following.
    route.NO_PATH = False
    follow = route.reference(anchor, 12.)
    assert route.HOLD_LOCAL is None
    assert route.NODE.position.resets == 2
    assert not np.allclose(follow, hold)
    assert follow[2] > 0.

    # A second stop locks the new pose instead of the initial anchor heading.
    route.CURRENT_STAGE = (0.7, -0.05)
    route.CURRENT_LOCAL = (0.7, 0.05, -0.2)
    route.NO_PATH = True
    second = route.reference(anchor, 13.)
    np.testing.assert_allclose(second, [0.7, 0.05, 2.1, -0.2])


def test_no_path_fallback_uses_current_xy_and_anchor_yaw_without_pose():
    _reset_route()
    route.CURRENT_LOCAL = None
    route.NO_PATH = True
    anchor = np.array([0., 0., 2.5, 0.4])
    np.testing.assert_allclose(route.reference(anchor, 1.), [0.5, 0.0, 2.1, 0.4])


def test_goal_arrival_latches_goal_and_freezes_yaw():
    _reset_route()
    anchor = np.array([0., 0., 2.5, 0.4])
    # Goal stage (2, 0) -> local (2, 0); current local (1.94, -0.04) is 0.072 m away.
    route.CURRENT_STAGE = (1.94, 0.04)
    route.CURRENT_LOCAL = (1.94, -0.04, 0.33)
    hold = route.reference(anchor, 10.)
    np.testing.assert_allclose(hold, [2.0, 0.0, 2.1, 0.33])
    assert route.GOAL_HOLD_LOCAL is not None
    assert any(name == 'goal_arrival_latched' for name, _ in route.NODE.events)
    assert route.NODE.position.resets == 1

    # Once latched, drift and yaw changes do not make the reference chase yaw around the goal.
    route.CURRENT_STAGE = (1.0, -0.5)
    route.CURRENT_LOCAL = (1.0, 0.5, 1.2)
    np.testing.assert_allclose(route.reference(anchor, 20.), hold)
    assert route.NODE.position.resets == 2  # periodic anti-windup reset during hold


def test_goal_arrival_not_latched_outside_radius():
    _reset_route()
    route.CURRENT_STAGE = (1.0, 0.0)
    route.CURRENT_LOCAL = (1.0, 0.0, 0.3)
    anchor = np.array([0., 0., 2.5, 0.4])
    route.reference(anchor, 10.)
    assert route.GOAL_HOLD_LOCAL is None
    assert route.NODE.position.resets == 0
    assert not any(name == 'goal_arrival_latched' for name, _ in route.NODE.events)


def test_slab_projection_clips_outside_leaves_without_edge_artifacts():
    counts = project_leaf_counts(
        [(-5., 0.5, -2.2, .06), (0.5, 0.5, -2.2, .06), (2.5, 0.5, -2.2, .06)],
        shape=(10, 10), origin=(0., 0.), res=.06)
    assert counts[0, 0] == 0
    assert counts[:, -1].sum() == 0
    assert counts[8, 8] > 0  # (0.5, 0.5) is at cell (8, 8)


def test_slab_filter_removes_sparse_and_small_components_only():
    counts = np.zeros((12, 12), dtype=np.uint16)
    counts[2:5, 2:5] = 2             # 3 x 3 dense block
    counts[9, 9] = 2                 # isolated single cell
    counts[0, 5:7] = 2               # 2-cell component
    counts[7, 9:11] = 3              # 2-cell component too
    counts[11, 0] = 1                # too few leaves

    out = filter_slab_mask(counts, min_cell_leaves=2, min_neighbors=1,
                           min_component_cells=4)
    assert out[2:5, 2:5].all()
    assert not out[9, 9]
    assert not out[0, 5:7].any()
    assert not out[7, 9:11].any()
    assert not out[11, 0]

    permissive = filter_slab_mask(counts, min_cell_leaves=1, min_neighbors=0,
                                  min_component_cells=1)
    assert permissive[9, 9] and permissive[11, 0]


def test_static_consistency_drops_only_small_ghost_components():
    counts = np.zeros((12, 12), dtype=np.uint16)
    counts[1:3, 1:3] = 3       # small 4-cell component near static occupancy
    counts[1:3, 6:8] = 3       # same size but outside the static shell
    counts[6:8, 1:5] = 3       # 8-cell component near static occupancy
    counts[9:11, 6:9] = 3      # 6-cell component near static occupancy
    static_distance = np.full((12, 12), 2.0)
    static_distance[1:3, 1:3] = 0.8
    static_distance[6:8, 1:5] = 0.8
    static_distance[9:11, 6:9] = 0.8

    out = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=1, min_component_cells=4,
        static_distance_m=static_distance, static_consistency_m=0.9,
        static_min_component_cells=8)
    assert not out[1:3, 1:3].any()       # small static-consistent ghost dropped
    assert out[1:3, 6:8].all()           # non-static small obstacle kept
    assert out[6:8, 1:5].all()           # strong component near static kept
    assert not out[9:11, 6:9].any()      # 6-cell static-consistent ghost dropped

    # Without the static-consistency gate, the two small static components stay.
    relaxed = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=1, min_component_cells=4)
    assert relaxed[1:3, 1:3].all() and relaxed[9:11, 6:9].all()


def test_static_consistency_drops_observed_14_cell_goal_ghost_at_default16():
    counts = np.zeros((20, 20), dtype=np.uint16)
    counts[2:4, 3:10] = 3  # 14-cell static-consistent residual seen around the goal
    distance = np.full((20, 20), 2.0)
    distance[2:4, 3:10] = 0.8
    kept8 = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=1, min_component_cells=4,
        static_distance_m=distance, static_consistency_m=0.9,
        static_min_component_cells=8)
    kept16 = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=1, min_component_cells=4,
        static_distance_m=distance, static_consistency_m=0.9,
        static_min_component_cells=16)
    assert kept8[2:4, 3:10].all()
    assert not kept16.any()


def test_static_fraction_threshold_drops_large_ghost_cloud_but_keeps_mixed_obstacle():
    counts = np.zeros((20, 20), dtype=np.uint16)
    counts[2:4, 2:5] = 3               # 6 cells, 100% static shell
    counts[6:8, 2:6] = 3               # 8 cells, 7/8 = 87.5% static shell
    counts[10:12, 2:6] = 3             # 8 cells, 6/8 = 75% static shell
    distance = np.full((20, 20), 2.0)
    distance[2:4, 2:5] = 0.8
    distance[6:8, 2:6] = 0.8
    distance[6, 5] = 1.2
    distance[10:12, 2:6] = 0.8
    distance[10:11, 4:6] = 1.2

    out = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=0, min_component_cells=4,
        static_distance_m=distance, static_consistency_m=0.9,
        static_min_component_cells=4, static_fraction_threshold=0.85)
    assert not out[2:4, 2:5].any()
    assert not out[6:8, 2:6].any()
    assert out[10:12, 2:6].all()

    old_behavior = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=0, min_component_cells=4,
        static_distance_m=distance, static_consistency_m=0.9,
        static_min_component_cells=4)
    assert old_behavior[2:4, 2:5].all()
    assert old_behavior[6:8, 2:6].all()
    assert old_behavior[10:12, 2:6].all()


def test_static_fraction_075_drops_observed_goal_residuals_but_keeps_mixed():
    counts = np.zeros((20, 20), dtype=np.uint16)
    counts[2:4, 2:9] = 3   # 14 cells, 11 inside shell (0.79)
    counts[10:12, 2:9] = 3  # 14 cells, 10 inside shell (0.71)
    distance = np.full((20, 20), 2.0)
    distance[2:4, 2:9] = 0.8
    distance[2, 6:9] = 1.2  # 11/14
    distance[10:12, 2:9] = 0.8
    distance[10, 6:9] = 1.2
    distance[11, 8] = 1.2  # 10/14
    out = filter_slab_mask(
        counts, min_cell_leaves=3, min_neighbors=0, min_component_cells=4,
        static_distance_m=distance, static_consistency_m=0.9,
        static_min_component_cells=16, static_fraction_threshold=0.75)
    assert not out[2:4, 2:9].any()
    assert out[10:12, 2:9].all()


def test_projection_metric_takes_cell_maximum():
    rows = [(0.5, 0.5, -2.2, .06, 0.8), (0.5, 0.5, -2.2, .06, 1.4)]
    counts = project_leaf_counts(rows, shape=(10, 10), origin=(0., 0.), res=.06)
    metric = project_leaf_max_metric(
        rows, shape=(10, 10), origin=(0., 0.), res=.06, metric_index=4)
    assert counts[8, 8] == 2
    assert metric[8, 8] == 1.4
    assert np.isneginf(metric[0, 0])


def test_temporal_confirmation_requires_current_frame_when_enabled():
    old = np.zeros((3, 3), dtype=bool)
    old[1, 1] = True
    current = np.zeros((3, 3), dtype=bool)
    history = [old, old, current, current]
    np.testing.assert_array_equal(confirm_slab_mask(history, 2), current)
    stale = confirm_slab_mask(history, 2, require_current=False)
    np.testing.assert_array_equal(stale, old)


def test_radius_outlier_filter_keeps_dense_surface_and_drops_particles():
    dense = [(x * .03, y * .03, -2.2, .06, 0.) for x in range(10) for y in range(10)]
    sparse = [(3.0 + i * .5, 3.0, -2.2, .06, 0.) for i in range(5)]
    kept = radius_outlier_filter(dense + sparse, radius_m=0.20,
                                 min_neighbors=16, passes=2)
    assert len(kept) == len(dense)
    assert all(row[0] < 1.0 for row in kept)
