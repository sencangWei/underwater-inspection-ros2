from math import inf, nan, sqrt
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from approach_speed_guard import approach_speed_limit


def limit(**overrides):
    inputs = dict(hull_clearance_m=1.15, covered=True, measurement_stamp_ns=900_000_000,
                  now_ns=1_000_000_000, max_measurement_age_ns=100_000_000,
                  safety_margin_m=.15, min_net_decel_mps2=.4, response_delay_s=.25,
                  speed_nonincreasing_during_delay=True)
    return approach_speed_limit(**{**inputs, **overrides})


@pytest.mark.parametrize('clearance,decel,delay', [
    pytest.param(1.15, .4, .25, id='forward'),
    pytest.param(.60, .25, .15, id='sway'),
    pytest.param(.75, .3, .35, id='reverse'),
    pytest.param(.85, .35, .20, id='diagonal'),
    pytest.param(.40, .25, .30, id='return'),
])
def test_directional_measurement_bound(clearance, decel, delay):
    result = limit(hull_clearance_m=clearance, min_net_decel_mps2=decel,
                   response_delay_s=delay)
    assert result > 0
    assert result * delay + result ** 2 / (2 * decel) == pytest.approx(clearance - .15)


def test_planner_only_restricts_and_does_not_supply_missing_coverage():
    safety_limit = limit()
    assert limit(planner_limit_mps=2 * safety_limit) == safety_limit
    assert limit(planner_limit_mps=safety_limit / 2) == safety_limit / 2
    assert limit(covered=False, planner_limit_mps=2 * safety_limit) == 0


def test_response_delay_zero_and_near_margin():
    assert limit(response_delay_s=0) == pytest.approx(sqrt(.8))
    # The direct hypot-minus-x subtraction rounds to zero for this case.
    gap = 1e-15
    assert limit(hull_clearance_m=gap, safety_margin_m=0, response_delay_s=100.) == pytest.approx(
        gap / 100., rel=1e-12, abs=0.)


@pytest.mark.parametrize('overrides', [
    {'covered': False}, {'covered': 1},
    {'measurement_stamp_ns': 899_999_999},  # One ns outside the freshness gate.
    {'measurement_stamp_ns': 1_000_000_001}, {'measurement_stamp_ns': False},
    {'max_measurement_age_ns': 0}, {'now_ns': 0},
    {'hull_clearance_m': None}, {'hull_clearance_m': .15}, {'hull_clearance_m': .149},
    {'hull_clearance_m': inf}, {'hull_clearance_m': nan}, {'hull_clearance_m': 10**512},
    {'min_net_decel_mps2': None}, {'min_net_decel_mps2': 0}, {'min_net_decel_mps2': -.1},
    {'response_delay_s': None}, {'response_delay_s': -.1}, {'response_delay_s': inf},
    {'safety_margin_m': -.01}, {'safety_margin_m': True},
    {'speed_nonincreasing_during_delay': False},
    {'planner_limit_mps': nan}, {'planner_limit_mps': -.1}, {'planner_limit_mps': 0},
])
def test_unproved_envelope_never_authorizes_movement(overrides):
    assert limit(**overrides) == 0.
