"""Core regression: contracts version and a small cross-layer planning pipeline."""

import numpy as np
import pytest

from b0.contracts import (
    CONTRACTS_VERSION,
    EchoRangeConfig,
    SensorProfile,
    SonarRangeResidual,
    SonarScan,
)
from b0.control import (
    StationHold,
    StationHoldConfig,
    approach_speed_limit,
    stopping_m,
)
from b0.mapping.volume import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume
from b0.navigation.planner3d import Planner3D
from b0.navigation.slab_filter import confirm_slab_mask, filter_slab_mask


def test_contracts_version_is_declared():
    assert CONTRACTS_VERSION == "1.0"
    scan = SonarScan(
        sensor_id="echo", stamp_ns=1, frame_id="b0_base_link_flu",
        ranges_m=np.array([1.0, np.nan]), azimuth_rad=np.zeros(2),
        elevation_rad=np.zeros(2), intensities=np.array([20.0, 0.0]))
    assert scan.n_beams == 2 and scan.valid_mask.tolist() == [True, False]
    assert SensorProfile(sensor_id="echo", sensor_type="sonar", topic="/t",
                         frame_id="f").sensor_id == "echo"
    assert EchoRangeConfig().max_range_m > 0
    assert SonarRangeResidual(beam_index=0, landmark_id=1, measured_range_m=1.0,
                              predicted_range_m=1.1, residual_m=-0.1, score=1.0).beam_index == 0


def test_core_planning_pipeline_cross_layer_smoke():
    volume = Volume(np.full((40, 30, 20), FREE, dtype=np.int8), (-1., -1., 1.5), 0.1, "local_ned")
    space = CertifiedSpace(volume, 0.25)
    start, goal = (-0.5, 0.2, 2.4), (2.0, 0.2, 2.4)
    path = space.plan(start, goal, fixed_depth=True)
    assert path[0] == pytest.approx(start) and path[-1] == pytest.approx(goal)
    assert all(space.edge_free(a, b) for a, b in zip(path, path[1:]))

    planner = Planner3D(volume, 0.25, preferred_depth=2.4, z_min=1.8, z_max=3.0)
    route3d = planner.plan(start, goal)
    assert len(route3d) >= 2
    assert all(planner.cert.edge_free(a, b) for a, b in zip(route3d, route3d[1:]))

    counts = np.zeros((12, 12), dtype=np.uint16)
    counts[2:5, 2:5] = 2
    mask = filter_slab_mask(counts, min_cell_leaves=2, min_neighbors=1, min_component_cells=4)
    assert mask[2:5, 2:5].all()
    history = [mask, mask]
    assert np.array_equal(confirm_slab_mask(history, 2), mask)

    hold = StationHold(StationHoldConfig())
    assert hold is not None
    assert stopping_m(0.05) > 0.0
    cap = approach_speed_limit(
        hull_clearance_m=1.0, covered=True, measurement_stamp_ns=100, now_ns=100,
        max_measurement_age_ns=50, safety_margin_m=0.2, min_net_decel_mps2=0.5,
        response_delay_s=0.2, speed_nonincreasing_during_delay=True)
    assert 0.0 < cap < 1.0
    assert not np.any(volume.voxels == OCCUPIED)
    assert (volume.voxels == UNKNOWN).sum() == 0
