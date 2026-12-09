from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit_t2_lateral_capture import counts_in_window, cylinder_ray, native_acoustic_decisions, stopping_observation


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
