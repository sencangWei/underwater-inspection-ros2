"""Control core direct tests (station hold, DOB, approach guard, rolling motion)."""

import pytest

from b0.control import (
    AppliedThrustInterval,
    DisturbanceObservation,
    HoldCommand,
    HorizontalDOB,
    HorizontalDOBConfig,
    HorizontalMotion,
    JoystickSample,
    PoseSample,
    StationHold,
    StationHoldConfig,
    VelocitySample,
    admissible_motion,
    approach_speed_limit,
    stopping_m,
    velocity_wrench,
    world_xy,
)
from b0.control.station_hold import (
    brake_force_with_near_zero_guard,
    fresh,
    horizontal_brake_force,
)


def test_approach_speed_limit_is_a_bounded_cap_not_a_command():
    def call(**overrides):
        args = dict(
            hull_clearance_m=1.0, covered=True, measurement_stamp_ns=100,
            now_ns=100, max_measurement_age_ns=50, safety_margin_m=0.2,
            min_net_decel_mps2=0.5, response_delay_s=0.2,
            speed_nonincreasing_during_delay=True, planner_limit_mps=None,
        )
        args.update(overrides)
        return approach_speed_limit(**args)

    assert call() == pytest.approx(0.8, abs=1e-9)
    assert call(planner_limit_mps=0.5) == 0.5
    assert call(covered=False) == 0.0
    assert call(measurement_stamp_ns=1) == 0.0
    assert call(speed_nonincreasing_during_delay=False) == 0.0
    assert call(safety_margin_m=1.0) == 0.0


def test_rolling_motion_limits_and_wrench_direction():
    assert world_xy(0.0, (1.0, 0.0)).tolist() == [1.0, 0.0]
    assert stopping_m(0.05) > 0.0
    assert admissible_motion((0.0, 0.0, 0.0), (0.03, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert not admissible_motion((0.2, 0.0, 0.0), (0.03, 0.0, 0.0, 0.0, 0.0, 0.0))
    assert not admissible_motion((0.0, 0.0, 0.0), (0.5, 0.0, 0.0, 0.0, 0.0, 0.0))
    drive = velocity_wrench(0.0, (0.0, 0.0), (1.0, 0.0))
    assert drive[0] > 0.0 and drive[1] == pytest.approx(0.0)
    brake = velocity_wrench(0.0, (0.03, 0.0), (0.0, 0.0), brake=True)
    assert brake[0] < 0.0


def test_station_hold_braking_and_freshness_helpers():
    assert horizontal_brake_force((1.0, -1.0), (2.0, 2.0), 5.0) == (-2.0, 2.0)
    guarded = brake_force_with_near_zero_guard(
        (0.0, 0.0), (1.0, -1.0), (2.0, 2.0), 5.0, 0.01, 0.05)
    assert guarded == (0.0, 0.0)
    assert fresh(100, 110, 20)
    assert not fresh(100, 130, 20)
    config = StationHoldConfig()
    hold = StationHold(config)
    assert isinstance(hold, StationHold)
    for cls in (JoystickSample, PoseSample, VelocitySample, HoldCommand):
        assert isinstance(cls, type)


def test_horizontal_dob_rejects_invalid_inputs_and_config():
    with pytest.raises(ValueError):
        HorizontalDOBConfig(
            effective_mass_kg=(0.0, 1.0), linear_damping=(1.0, 1.0),
            quadratic_damping=(0.0, 0.0), filter_tau_s=0.5,
            max_compensation_n=1.0, max_age_ns=100, min_interval_ns=10,
            max_interval_ns=50)
    config = HorizontalDOBConfig(
        effective_mass_kg=(62.0, 62.0), linear_damping=(1.0, 1.0),
        quadratic_damping=(0.0, 0.0), filter_tau_s=0.5,
        max_compensation_n=1.0, max_age_ns=100, min_interval_ns=10,
        max_interval_ns=50)
    dob = HorizontalDOB(config)
    observation = dob.observe(100, None)
    assert isinstance(observation, DisturbanceObservation)
    assert observation.status == "motion_unavailable"
    assert observation.disturbance_ne_n == (0.0, 0.0)
    assert AppliedThrustInterval is not None and HorizontalMotion is not None
