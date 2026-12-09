"""Exercise source-time propagation, acceptance, and stale-data refusal."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from acoustic_startup_shadow import MAX_ANCHOR_AGE_NS, NS, make_payload


ANCHOR = 10*NS
BIAS = dict(accelerometer_bias_mps2=[0.]*3, gyro_bias_radps=[0.]*3)
DATA = dict(status="accepted", available_ns=ANCHOR+900_000_000,
            seed=dict(stamp_ns=ANCHOR, velocity_body_mps=[.18,.03,0.], gravity_body_mps2=[0.,0.,9.81]))


def samples(end):
    t = np.arange(ANCHOR, end+1, 20_000_000)
    return t, np.zeros((len(t),3)), np.tile([0.,0.,-9.81], (len(t), 1))


def test_propagated_stamp_preserves_original_acoustic_age():
    now = ANCHOR+1_145_000_000
    imu = samples(now)
    result, reason = make_payload(DATA, imu, BIAS, now)
    assert reason is None
    assert result["acoustic_anchor_ns"] == ANCHOR
    assert result["anchor_age_ns"] == 1_145_000_000
    assert result["seed_reference_ns"] == imu[0][-1] == result["evidence_available_ns"]
    assert result["seed_age_ns"] == 5_000_000
    assert result["velocity_body_mps"] == pytest.approx([.18,.03,0.])


def test_fresh_imu_cannot_relabel_an_expired_acoustic_anchor():
    now = ANCHOR+MAX_ANCHOR_AGE_NS+1
    assert make_payload(DATA, samples(now), BIAS, now) == (None, "acoustic_anchor_stale")


@pytest.mark.parametrize("imu_age", (-20_000_000, 80_000_000))
def test_cannot_propagate_using_future_or_stale_imu(imu_age):
    now = ANCHOR+NS
    assert make_payload(DATA, samples(now-imu_age), BIAS, now) == (None, "waiting_for_fresh_imu")


def test_time_gap_fails_even_with_fresh_latest_sample():
    now = ANCHOR+NS
    imu = samples(now)
    keep = (imu[0] < ANCHOR+100_000_000) | (imu[0] > ANCHOR+200_000_000)
    assert make_payload(DATA, tuple(v[keep] for v in imu), BIAS, now) == (None, "imu_gap_or_nonfinite_sample")
