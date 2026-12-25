from math import hypot
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_active_brake import ActiveBrake, BRAKE_FORCE_LIMIT_N, BRAKE_MAX_AGE_NS, BRAKE_TAIL_NS


START = 4_000_000_000


def admitted(stamp=START, **overrides):
    return dict(dict(source_ns=stamp, feedback_source='svin2', truth_comparison=False,
                     time_status='valid', horizontal_valid=True, frame_id='local_ned',
                     child_frame_id='bluerov2/base_link', twist_valid_axes=[0, 1, 5]), **overrides)


def assert_zero(command, *, reason=None):
    assert (command.fx_n, command.fy_n) == (0., 0.)
    if reason is not None:
        assert command.reason == reason


def test_body_damping_opposes_both_velocity_components_and_caps_vector():
    brake = ActiveBrake(START)
    v = (.3, -.4)
    command = brake.command(START, stamp_ns=START, velocity_body_xy=v, status=admitted())
    assert command.reason == 'active_damping'
    assert hypot(command.fx_n, command.fy_n) == pytest.approx(BRAKE_FORCE_LIMIT_N)
    assert (command.fx_n, command.fy_n) == pytest.approx((-9., 12.))
    command = brake.command(START, stamp_ns=START, velocity_body_xy=(0., .25), status=admitted())
    assert (command.fx_n, command.fy_n) == pytest.approx((0., -12.6))


@pytest.mark.parametrize('velocity', [(0., 0.), (.04, 0.), (0., -.039)])
def test_near_zero_velocity_does_not_reverse(velocity):
    command = ActiveBrake(START).command(START, stamp_ns=START,
                                         velocity_body_xy=velocity, status=admitted())
    assert_zero(command, reason='below_speed_deadband')


@pytest.mark.parametrize('status', [None, admitted(START+1), admitted(horizontal_valid=False),
                                    admitted(time_status='stale'), admitted(feedback_source='truth'),
                                    admitted(truth_comparison=True), admitted(frame_id='world_ned'),
                                    admitted(child_frame_id='world_ned'), admitted(twist_valid_axes=[0, 5]),
                                    admitted(twist_valid_axes=[False, True, 5])])
def test_missing_or_unadmitted_feedback_falls_to_zero(status):
    command = ActiveBrake(START).command(START, stamp_ns=START, velocity_body_xy=(.2, -.4), status=status)
    assert_zero(command, reason='unadmitted_horizontal_velocity')
    assert not command.finished


@pytest.mark.parametrize('velocity', [(float('nan'), 0.), (0., float('inf')), (.5,), (1., 2., 3.)])
def test_nonfinite_or_malformed_velocity_falls_to_zero(velocity):
    command = ActiveBrake(START).command(START, stamp_ns=START, velocity_body_xy=velocity, status=admitted())
    assert_zero(command, reason='invalid_horizontal_velocity')


def test_uses_unchanged_router_age_bound_and_rejects_future_sample():
    brake = ActiveBrake(START)
    now = START + BRAKE_MAX_AGE_NS
    assert brake.command(now, stamp_ns=START, velocity_body_xy=(.2, 0.), status=admitted()).fx_n < 0
    assert_zero(brake.command(now+1, stamp_ns=START, velocity_body_xy=(.2, 0.), status=admitted()),
                reason='stale_or_future_horizontal_velocity')
    future = now+2
    assert_zero(brake.command(now+1, stamp_ns=future, velocity_body_xy=(.2, 0.), status=admitted(future)),
                reason='stale_or_future_horizontal_velocity')


def test_loss_or_reacquisition_cannot_extend_immutable_deadline():
    brake = ActiveBrake(START)
    assert_zero(brake.command(START + 100_000_000), reason='unadmitted_horizontal_velocity')
    stop = START + BRAKE_TAIL_NS
    assert brake.command(stop-1, stamp_ns=stop-1, velocity_body_xy=(.2, 0.), status=admitted(stop-1)).fx_n < 0
    command = brake.command(stop, stamp_ns=stop, velocity_body_xy=(.2, 0.), status=admitted(stop))
    assert command.finished
    assert_zero(command, reason='deadline')
    assert_zero(brake.command(stop-1), reason='deadline')


def test_clock_regression_latches_stop():
    brake = ActiveBrake(START)
    brake.command(START+10)
    command = brake.command(START+9)
    assert command.finished
    assert_zero(command, reason='invalid_source_clock')
    assert_zero(brake.command(START+11, stamp_ns=START, velocity_body_xy=(.2, 0.), status=admitted()),
                reason='invalid_source_clock')
