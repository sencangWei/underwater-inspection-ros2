import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_acoustic_inertial_shadow import parse_pair
from t2_causal_xy import CausalXY, NS
from score_t2_causal_xy_ros import aligned_errors


START = 10 * NS
STEP = 20_000_000
Q = (0, 0, 0, 1)
ZERO = (0, 0, 0)


def pair(ref, mov, avail, x=0, y=.1):
    ns = lambda seconds: START + round(seconds * NS)
    return parse_pair(f"{ns(ref)} {ns(mov)} {ns(avail)} {ns(ref)} {ns(mov)} {x} {y}")


def test_acoustic_update_can_only_move_future_positions_and_preserves_axis():
    engine = CausalXY(START)
    before = []
    engine.feed_pair(pair(.2, .4, .6))
    for i in range(45):
        tick = START + i * STEP
        engine.feed_attitude(tick, Q)
        before.append(engine.feed_imu(tick, ZERO, ZERO))
    assert engine.updates == 1
    assert np.allclose(before[30].position, ZERO[:2])
    assert before[31].position[1] < 0      # Body right is negative native Y.
    assert before[-1].position[0] == 0
    assert not before[-1].recent_acoustic


def test_overlapping_support_is_not_counted_and_acoustic_expires():
    engine = CausalXY(START)
    for p in (pair(.2, .4, .6), pair(.3, .5, .7), pair(1., 1.2, 1.4)):
        engine.feed_pair(p)
    samples = []
    for i in range(251):
        tick = START + i * STEP
        engine.feed_attitude(tick, Q)
        samples.append(engine.feed_imu(tick, ZERO, ZERO))
    assert engine.updates == 2
    assert samples[70].recent_acoustic
    assert not samples[-1].recent_acoustic


def test_missing_attitude_is_not_replaced_by_future_attitude():
    engine = CausalXY(START - STEP)
    engine.feed_attitude(START + STEP, Q)
    assert engine.feed_imu(START, ZERO, ZERO) is None


def test_gap_latches_ineligible_without_fake_recovery():
    errors = []
    engine = CausalXY(START, lambda event, **row: errors.append(event))
    for i in (0, 1, 5, 6):
        tick = START + i * STEP
        engine.feed_attitude(tick, Q)
        value = engine.feed_imu(tick, ZERO, ZERO)
        assert (value is None) == (i >= 5)
    assert engine.unbridged
    assert errors == ["unbridged"]


def test_qualification_scores_identical_stamps_in_ned():
    ticks = np.array([10, 20, 30], dtype=np.int64)
    ned = np.array([[3., -4.], [4., -2.], [5., -1.]])
    native = ned * [1., -1.]
    native_pose = np.c_[native, np.tile([1., 0., 0., 0.], (3, 1))]
    truth_pose = np.c_[ned, np.tile(Q, (3, 1))]
    reference, raw, corrected = aligned_errors(ticks, native, ticks, native_pose, ticks, truth_pose)
    assert np.allclose(reference, raw)
    assert np.allclose(reference, corrected)
