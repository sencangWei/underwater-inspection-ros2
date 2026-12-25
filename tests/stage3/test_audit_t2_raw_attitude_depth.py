import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_raw_attitude_depth import G, imu_down, tilt


def test_static_specific_force_and_ned_tilt_signs():
    expected = [0.13, -0.24]
    down = Rotation.from_euler('xyz', [*expected, 0.6]).inv().apply([0, 0, 1])
    ticks = np.arange(80)*20_000_000
    stamps, rows = imu_down(ticks, np.zeros((len(ticks), 3)), np.tile(-G*down, (len(ticks), 1)))
    assert stamps[0] == 1_000_000_000
    np.testing.assert_allclose(tilt(rows[-1][0]), expected, atol=1e-10)


def test_raw_gyro_propagates_body_down_when_accel_is_rejected():
    ticks = np.arange(81)*20_000_000
    gyro = np.zeros((len(ticks), 3))
    gyro[51:, 0] = 0.2
    accel = np.tile([0., 0., -G], (len(ticks), 1))
    accel[51:, 2] = -2*G
    _, rows = imu_down(ticks, gyro, accel)
    assert rows[-1][1] == 0
    np.testing.assert_allclose(tilt(rows[-1][0]), [(29+0.5)*0.02*0.2, 0], atol=1e-10)


def test_estimate_before_future_measurement_is_unchanged():
    ticks = np.arange(90)*20_000_000
    gyro = np.zeros((len(ticks), 3))
    accel = np.tile([0., 0., -G], (len(ticks), 1))
    _, baseline = imu_down(ticks, gyro, accel)
    gyro[70:] = [0.4, 0.5, 0.6]
    accel[70:] = [0., 0., -2*G]
    _, variant = imu_down(ticks, gyro, accel)
    np.testing.assert_array_equal([r[0] for r in baseline[:20]], [r[0] for r in variant[:20]])
    assert not np.allclose(baseline[-1][0], variant[-1][0])
