from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_lateral_capture import (
    aligned_planar_drift, counts_in_window, cylinder_ray, native_acoustic_decisions,
    relative_body_xy, stopping_observation,
)


def test_first_measurable_pillar_ray_and_vertical_or_horizontal_misses():
    at = np.array([0., 0., 2.5])
    center = np.array([3., .0, 3.])
    assert cylinder_ray(at, np.array([1., 0., 0.]), center, .75, 5.2) == 2.25
    assert cylinder_ray(at, np.array([0., 1., 0.]), center, .75, 5.2) is None
    assert cylinder_ray(at, np.array([1., 0., 0.]), center, .75, .5) is None


def test_repeated_same_bearing_does_not_add_new_angular_coverage():
    raw = [dict(source_ns=t, bearing_bin=b, confirmed_target='pillar_main')
           for t, b in ((1, -4), (2, -4), (3, -2), (4, 12))]
    assert counts_in_window(raw, 1, 3) == {'pillar_main': 2, 'pillar_side': 0}


def test_factor_and_rejection_are_not_conflated():
    log = ('[STAGE2_RELATIVE_XY_FACTOR] reference_ns=100 moving_ns=200 frame_ns=300\n'
           '[STAGE2_RELATIVE_XY_REJECT] reference_ns=300 moving_ns=400 reason=missing_live_bounded_bracket')
    data = native_acoustic_decisions(log)
    assert data[(100, 200)]['decision'] == 'FACTOR'
    assert data[(300, 400)]['reason'] == 'missing_live_bounded_bracket'


def test_stop_tail_exposes_nonzero_drift_even_with_no_horizontal_wrench():
    ticks = np.array([0, 100_000_000, 200_000_000, 300_000_000])
    xyz = np.array([[0, 0, 2.5], [.0, .02, 2.5], [.0, .04, 2.5], [.0, .06, 2.5]])
    out = stopping_observation(ticks, xyz, {'source_ns': 0}, 300_000_000, [])
    assert out['displacement_ne_m'] == [0., .06]
    assert np.isclose(out['tail_speed_over_last_0_2_s_mps'], .2)
    assert out['nonzero_horizontal_wrenches_after_trigger'] == 0


def test_drift_aligns_at_first_matched_sample_only():
    t = np.arange(11) * 10_000_000
    pos = np.column_stack((np.arange(11) * 0.1, np.zeros(11)))
    e = np.array([[0., 2.], [0., 1.8], [0., 1.8]])
    out = aligned_planar_drift(t, pos, np.zeros(11), t[[1, 3, 8]], e,
                               np.full(3, -np.pi/2), t[1])
    assert len(out) == 3
    assert np.isclose(out[1]['planar_error_m'], 0.)
    assert np.isclose(out[2]['planar_error_m'], 0.5)


def test_drift_rejects_far_away_alignment_or_interpolation_gap():
    t = np.array([100, 110, 450, 460]) * 1_000_000
    xy = np.zeros((4, 2))
    assert aligned_planar_drift(t, xy, np.zeros(4), t[[3]], xy[:1], np.zeros(1), t[0]) == []
    assert aligned_planar_drift(t, xy, np.zeros(4), t[[2]], xy[:1], np.zeros(1), t[0]) == []


def test_sonar_comparison_uses_reference_forward_and_right_not_world_axes():
    t = np.arange(6) * 10_000_000
    xy = np.column_stack((np.arange(6) * 0.05, np.arange(6) * 0.10))
    yaw = np.full(6, np.pi/2)
    assert np.allclose(relative_body_xy(t, xy, yaw, 15_000_000, 35_000_000, 30_000_000),
                       [0.2, -0.1])
    assert relative_body_xy(t, xy, yaw, 15_000_000, 35_000_000, 1_000_000) is None
