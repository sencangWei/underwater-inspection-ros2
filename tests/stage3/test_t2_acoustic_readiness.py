from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_acoustic_readiness import acoustic_readiness
from t2_short_range_beam import BINS, MAX_M, MIN_M, short_rows
from replay_t2_fixture_inertial import supported_attitude, verify_white_gyro_fixture


def packet(lo, ref, moving, hi, receipt):
    return dict(status="accepted", support_first_ns=lo, reference_ns=ref, moving_ns=moving,
                support_last_ns=hi, available_ns=receipt, decision_clock_ns=receipt,
                T_reference_moving={'x_m': .15, 'y_m': .1})


def test_readiness_ages_from_moving_sample_and_needs_disjoint_support():
    s = 1_000_000_000
    a = packet(1*s, 2*s, 3*s, 4*s, 4*s)
    reused = packet(4*s, 4*s, 5*s, 6*s, 6*s)
    b = packet(5*s, 5*s, 6*s, 7*s, 7*s)
    late = packet(8*s, 8*s, 9*s, 10*s, 12*s)
    result = acoustic_readiness([a,reused,b,late], 0, 15*s)
    assert result['fresh_spans_task_s'] == [[7.,9.5]]
    assert result['usable_packets'] == 2
    assert result['observer_wire_drops'] == {'shared_acoustic_support': 1, 'observer_packet_gate': 1}
    assert result['end_stale_s'] == 5.5


def test_readiness_allows_pre_task_support_but_not_pre_task_anchors():
    s = 1_000_000_000
    stale_anchor = packet(s, s, 3*s, 3*s, 3*s)
    a = packet(s, 2*s, 3*s, 4*s, 4*s)
    b = packet(5*s, 5*s, 6*s, 7*s, 7*s)
    result = acoustic_readiness([stale_anchor, a, b], 2*s, 10*s)
    assert result['usable_packets'] == 2
    assert result['observer_wire_drops'] == {'not_task_causal': 1}
    assert result['fresh_spans_task_s'] == [[5., 7.5]]


def test_short_grid_keeps_strict_shape_and_native_peak_without_interpolation():
    original = SimpleNamespace(tick=lambda stamp: stamp, POLICY={
        'scan': {'step_deg': .9},
        'native_detector': {'near_limit_m': 8., 'threshold_u8': 25., 'minimum_active_run': 3},
    })
    ranges = np.linspace(MAX_M, MIN_M, BINS)
    intensity = np.zeros(BINS)
    intensity[50:53] = [31,43,32]
    b = SimpleNamespace(header=SimpleNamespace(stamp=1,frame_id='bluerov2/msis'),
                        angle_min=0.,angle_max=0.,angle_increment=0.,time_increment=0.,
                        ranges=ranges,intensities=intensity)
    sound, = short_rows(original, [b])
    assert sound['range_bin'] == 51 and sound['range_m'] == ranges[51]
    b.ranges = ranges[:-1]
    invalid, = short_rows(original, [b])
    assert invalid['status'] == 'invalid_native_beam'
    assert invalid['range_m'] is None


def test_static_bootstrap_levels_tilt_without_a_truth_yaw():
    gyro = np.tile([.0001, -.0002, .0003], (100,1))
    specific = np.tile([.6, -.8, -9.76], (100,1))
    q,bias = supported_attitude(gyro,specific)
    assert np.allclose(q.apply(specific[0])[:2], [0.,0.], atol=1e-10)
    assert q.apply(specific[0])[2] > 0
    assert np.allclose(bias,gyro[0])
    gyro[0,0] = 1.
    with pytest.raises(ValueError, match='stationary'):
        supported_attitude(gyro,specific)


def test_white_gyro_assumption_requires_the_verified_scene(tmp_path):
    env = dict(capture='actual_stonefish_beam_rendering',mode='programmed_sensor_fixture')
    world = tmp_path/'world.scn'
    snapshot = '''<scenario><animated name="t2_sector_fixture"><sensor type="imu">
        <ros_publisher topic="/t2_sector_fixture/imu"/>
        <noise angle="0.002 0.002 0.002" angular_velocity="0.001 0.001 0.001"
               linear_acceleration="0.005 0.005 0.005"/>
        </sensor></animated></scenario>'''
    world.write_text(snapshot)
    verify_white_gyro_fixture(env,world)
    with pytest.raises(ValueError, match='restricted'):
        verify_white_gyro_fixture({**env,'capture':'field'},world)
    world.write_text(snapshot.replace('<noise ', '<noise bias="0.001" '))
    with pytest.raises(ValueError, match='white-noise-only'):
        verify_white_gyro_fixture(env,world)
