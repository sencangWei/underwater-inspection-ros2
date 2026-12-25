from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'stage3'))
from local_mapping_odom import admitted_stamp, convert_odom
from stereo_rig import read_stereo_rig, rectified_projection


def info(tx=0., distortion=0.):
    return SimpleNamespace(width=640, height=480, distortion_model='plumb_bob', d=(distortion, 0, 0, 0, 0),
                           k=(417., 0., 320., 0., 417., 240., 0., 0., 1.), r=tuple(np.eye(3).ravel()),
                           p=(417., 0., 320., tx, 0., 417., 240., 0., 0., 0., 1., 0.))


def test_right_tx_from_scene_baseline_leaves_left_and_original_alone():
    _, baseline = read_stereo_rig(ROOT / 'stage1/scenes/robot.scn.in')
    assert baseline == pytest.approx(.12)
    uncorrected = info()
    assert rectified_projection(uncorrected, 'right', baseline)[3] == pytest.approx(-50.04)
    assert rectified_projection(uncorrected, 'left', baseline) == uncorrected.p
    assert uncorrected.p[3] == 0.


@pytest.mark.parametrize('invalid', [info(tx=-5.), info(distortion=.002)])
def test_real_or_conflicting_calibration_is_not_changed(invalid):
    with pytest.raises(ValueError):
        rectified_projection(invalid, 'right', .12)


def test_admission_excludes_horizontal_only_truth_and_stale():
    valid = dict(feedback_source='svin2', truth_comparison=False, time_status='valid', full_state_valid=True,
                 odometry_published=True, source_ns=100)
    assert admitted_stamp(valid) == 100
    for changes in (dict(feedback_source='truth'), dict(truth_comparison=True), dict(time_status='invalid'),
                    dict(full_state_valid=False), dict(odometry_published=False)):
        assert admitted_stamp(dict(valid, **changes)) is None


def test_flu_conversion_basis_stamp_and_covariance():
    Odometry = pytest.importorskip('nav_msgs.msg').Odometry
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = 15, 123
    msg.header.frame_id, msg.child_frame_id = 'local_ned', 'bluerov2/base_link'
    p = msg.pose.pose.position
    p.x, p.y, p.z = 1., 2., 3.
    msg.pose.pose.orientation.w = 1.
    cov = np.eye(6)
    cov[0, 1] = cov[1, 0] = .13
    msg.pose.covariance = cov.ravel().tolist()
    out = convert_odom(msg)
    assert out.header.stamp == msg.header.stamp
    assert (out.header.frame_id, out.child_frame_id) == ('stage3_odom', 'stage3_base_link')
    assert (out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z) == (1., -2., -3.)
    assert abs(out.pose.pose.orientation.w) == pytest.approx(1.)
    assert out.pose.covariance[1] == pytest.approx(-.13)
    assert msg.pose.covariance[1] == pytest.approx(.13)
    msg.header.frame_id = 'world_ned'
    with pytest.raises(ValueError):
        convert_odom(msg)


def test_mapping_pressure_rejects_future_stale_and_regressive_epoch_and_keeps_xy():
    from local_mapping_odom import MappingPressure
    from sensor_msgs.msg import FluidPressure
    from nav_msgs.msg import Odometry
    pressure = FluidPressure()
    pressure.header.frame_id = 'bluerov2/pressure'
    pressure.header.stamp.sec = 3
    pressure.fluid_pressure = 2.5 * 1031. * 9.81
    gate = MappingPressure()
    t = 3_000_000_000
    gate.observe(pressure, t)
    assert gate.at(t, t) is None
    gate.observe_clock(t, t)
    assert gate.at(t - 1, t) is None
    assert gate.at(t, t - 1) is None
    sample = gate.at(t, t)
    assert sample[2] == pytest.approx(2.5)
    pose = Odometry()
    pose.header.frame_id, pose.child_frame_id = 'local_ned', 'bluerov2/base_link'
    pose.header.stamp.sec = 3
    pose.pose.pose.orientation.w = 1.
    pose.pose.pose.position.x, pose.pose.pose.position.z = 2., 3.
    original = convert_odom(pose)
    corrected = convert_odom(pose, gauge_depth=sample)
    assert original.pose.pose.position.z == -3.
    assert corrected.pose.pose.position.z == pytest.approx(-2.5)
    assert original.header == corrected.header
    assert original.pose.pose.orientation == corrected.pose.pose.orientation
    assert corrected.pose.pose.position.x == original.pose.pose.position.x == 2.
    assert gate.at(t + 250_000_001, t) is None
    assert gate.at(t, t + 600_000_001) is None
    gate.observe_clock(t - 100, t + 100)
    assert gate.at(t, t + 100) is None


def test_pressure_mapping_publishes_single_admitted_pose_and_identical_tf():
    from cloud_inputs import Inputs
    from local_mapping_odom import MappingPressure
    from sensor_msgs.msg import FluidPressure
    from nav_msgs.msg import Odometry
    from time import monotonic_ns
    from collections import Counter

    pose = Odometry()
    pose.header.frame_id, pose.child_frame_id = 'local_ned', 'bluerov2/base_link'
    pose.header.stamp.sec = 3
    pose.pose.pose.orientation.w = 1.
    key = 3_000_000_000
    odometry, tf = [], []
    gate = MappingPressure()
    node = SimpleNamespace(epoch_changed=False, last_odom=0, admissions={}, odometry={key:pose},
                           mapping_pressure=gate, counts=Counter(),
                           odom_out=SimpleNamespace(publish=odometry.append),
                           dynamic=SimpleNamespace(sendTransform=tf.append))
    Inputs.publish_odom(node, key)
    assert not odometry and not tf
    node.admissions[key] = True
    Inputs.publish_odom(node, key)
    assert not odometry and not tf
    pressure = FluidPressure()
    pressure.header.frame_id = 'bluerov2/pressure'
    pressure.header.stamp.sec = 3
    pressure.fluid_pressure = 10114.11
    now = monotonic_ns()
    gate.observe_clock(key, now)
    gate.observe(pressure, now)
    node.admissions[key], node.odometry[key] = True, pose
    Inputs.publish_odom(node, key)
    assert len(tf) == len(odometry) == 1
    assert tf[0].header.stamp == odometry[0].header.stamp == pose.header.stamp
    assert tf[0].transform.translation.z == odometry[0].pose.pose.position.z == pytest.approx(-1.)
    assert tf[0].transform.rotation == odometry[0].pose.pose.orientation
