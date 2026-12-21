from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from covariance_calibration import (XY_BASE_SCALE, YAW_BASE_SCALE,
                                    XY_DRIFT_STD_PER_S, YAW_DRIFT_STD_PER_S,
                                    calibrate_pose_covariance,
                                    calibrate_horizontal_covariance)
from feedback_contract import FeedbackContract, RawOdom, RawPressure


def test_calibration_scales_and_adds_documented_drift():
    c = np.diag([1., 2., 3., 4., 5., 6.])
    out = calibrate_pose_covariance(c, 100.)
    assert out[0, 0] == pytest.approx(XY_BASE_SCALE + (XY_DRIFT_STD_PER_S * 100.) ** 2)
    assert out[1, 1] == pytest.approx(2. * XY_BASE_SCALE + (XY_DRIFT_STD_PER_S * 100.) ** 2)
    assert out[2, 2] == pytest.approx(3.)
    assert out[3, 3] == pytest.approx(4.)
    assert out[4, 4] == pytest.approx(5.)
    assert out[5, 5] == pytest.approx(6. * YAW_BASE_SCALE + (YAW_DRIFT_STD_PER_S * 100.) ** 2)
    assert np.array_equal(calibrate_pose_covariance(c.ravel(), 100.), out.ravel())
    h = c[np.ix_([0, 1, 5], [0, 1, 5])]
    assert calibrate_horizontal_covariance(h, 100.) == pytest.approx(out[np.ix_([0, 1, 5], [0, 1, 5])])


def test_calibration_keeps_positive_semidefinite_and_rejects_bad_input():
    c = np.diag([1e-5, 2e-5, 3e-5, 4e-5, 5e-5, 6e-5])
    out = calibrate_pose_covariance(c, 200.)
    assert np.linalg.eigvalsh(out).min() > 0.
    with pytest.raises(ValueError):
        calibrate_pose_covariance(np.eye(5), 1.)
    with pytest.raises(ValueError):
        calibrate_horizontal_covariance(np.eye(2), 1.)
    with pytest.raises(ValueError):
        calibrate_pose_covariance(c, float('nan'))


def test_feedback_contract_applies_calibration_to_forwarded_pose_only():
    base = 5_000_000_000
    wall = 50_000_000_000
    ident = np.eye(6).ravel()
    router = FeedbackContract('svin2', session_id='test', allow_status_covariance=True,
                              calibrate_covariance=True)
    for index in range(3):
        router.observe_clock(base + (index - 2) * 10_000_000, wall + (index - 2) * 10_000_000)
    scale = 1031. * 9.81

    def odom(stamp):
        return RawOdom(stamp, 'world', 'world', (1., 2., 3.), (1., 0., 0., 0.),
                       (1., 2., 3.), (0., 0., .2), ident, ident)

    def status(stamp):
        return dict(source_ns=stamp, horizontal_valid=True)

    assert router.observe_pressure(RawPressure(base - 10_000_000, 'bluerov2/pressure', scale * 2.5, 400.), wall)
    assert router.observe_odom('svin2', odom(base), wall)
    assert router.observe_status('svin2', status(base), wall)
    first = router.evaluate(wall)
    assert first.odometry is not None and first.status['covariance_calibrated'] is True
    assert np.diag(np.asarray(first.odometry.pose_covariance).reshape(6, 6)) == pytest.approx(
        [1., 1., 1., 1., 1., YAW_BASE_SCALE])

    later = base + 100_000_000_000
    router.observe_clock(later, wall + 100_000_000_000)
    router.observe_pressure(RawPressure(later - 10_000_000, 'bluerov2/pressure', scale * 2.5, 400.),
                            wall + 100_000_000_000)
    assert router.observe_odom('svin2', odom(later), wall + 100_000_000_000)
    assert router.observe_status('svin2', status(later), wall + 100_000_000_000)
    out = router.evaluate(wall + 100_000_000_000)
    pose = np.asarray(out.odometry.pose_covariance).reshape(6, 6)
    assert pose[0, 0] == pytest.approx(1. + (XY_DRIFT_STD_PER_S * 100.) ** 2)
    assert pose[1, 1] == pytest.approx(1. + (XY_DRIFT_STD_PER_S * 100.) ** 2)
    assert pose[5, 5] == pytest.approx(YAW_BASE_SCALE + (YAW_DRIFT_STD_PER_S * 100.) ** 2)
    assert out.odometry.twist_covariance == tuple(ident)
