from dataclasses import replace
from math import pi
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from local_ned_feedback import (BODY_FRAME, LOCAL_FRAME, GaugePressure, LocalNedFeedback,
                                WorldOdom)


START = 1_000_000_000
DEPTH = 2.6
SCALE = 1031. * 9.81
FRD_TO_NATIVE_AT_ZERO = Rotation.from_rotvec([pi, 0., 0.])


def odom(stamp=START, position=(3., -7., .15), parent_heading=0., pitch=0., roll=0.,
         body_v=(1.2, -0.7, .3), body_w=(.3, .4, -.5)):
    local_from_body = Rotation.from_euler("xyz", [roll, pitch, parent_heading])
    world_from_body = FRD_TO_NATIVE_AT_ZERO * local_from_body
    return WorldOdom(stamp, position, tuple(world_from_body.as_quat()),
                     tuple(world_from_body.apply(body_v)), tuple(world_from_body.apply(body_w)))


def pressure(stamp=START - 100_000_000, receipt=START - 50_000_000, pa=SCALE * DEPTH):
    return GaugePressure(stamp, receipt, pa)


def test_initial_local_origin_and_gauge_depth_preserve_original_acquisition():
    first = odom()
    mapper = LocalNedFeedback.anchor(first, pressure(), START + 40_000_000)
    sample = mapper.convert(first, START + 45_000_000)
    assert sample.stamp_ns == START
    assert mapper.pressure_stamp_ns == START - 100_000_000
    assert sample.position == pytest.approx((0, 0, DEPTH))
    assert sample.frame_id == LOCAL_FRAME
    assert sample.child_frame_id == BODY_FRAME
    assert sample.yaw_rad == pytest.approx(0.)
    assert sample.linear_body == pytest.approx((1.2, -.7, .3))


def test_world_right_down_change_and_body_twist_under_tilted_turn():
    mapper = LocalNedFeedback.anchor(odom(), pressure(), START + 1)
    sample = odom(START + 100_000_000, (3.4, -7.6, -.05), parent_heading=pi / 2,
                  pitch=-.23, roll=.31)
    actual = mapper.convert(sample, START + 150_000_000)
    assert actual.position == pytest.approx((.4, .6, 2.8))
    assert actual.linear_body == pytest.approx((1.2, -.7, .3))
    assert actual.angular_body == pytest.approx((.3, .4, -.5))
    assert actual.yaw_rad == pytest.approx(pi / 2)
    attitude = Rotation.from_quat(actual.orientation_xyzw).as_matrix()
    expected = Rotation.from_euler("xyz", [.31, -.23, pi / 2]).as_matrix()
    assert attitude == pytest.approx(expected)


@pytest.mark.parametrize('yaw0',[pi,-pi,pi-1e-5,-pi+1e-5,1.23])
def test_visual_heading_anchors_in_first_body_projection_without_truth(yaw0):
    first = odom(parent_heading=yaw0,pitch=.18,roll=-.39)
    mapper = LocalNedFeedback.anchor(first,pressure(),START+1,align_heading=True)
    at_origin = mapper.convert(first,START+1)
    assert at_origin.yaw_rad==pytest.approx(0.,abs=1e-12)
    assert at_origin.position==pytest.approx((0.,0.,DEPTH))
    posture = Rotation.from_quat(at_origin.orientation_xyzw)
    assert posture.as_matrix()==pytest.approx(Rotation.from_euler('xyz',[-.39,.18,0.]).as_matrix())
    delta = np.array([.7,-.2,.13])
    world_from_local = FRD_TO_NATIVE_AT_ZERO * Rotation.from_euler('z',yaw0)
    native_position = np.array(first.position) + world_from_local.apply(delta)
    sample = odom(START+100_000_000,tuple(native_position),parent_heading=yaw0+.36,
                  pitch=.09,roll=.04,body_v=(.71,-.2,.13),body_w=(.05,.18,.22))
    actual = mapper.convert(sample,sample.stamp_ns)
    assert actual.position==pytest.approx((.7,-.2,DEPTH+.13))
    assert actual.yaw_rad==pytest.approx(.36)
    assert actual.linear_body==pytest.approx((.71,-.2,.13))
    assert actual.angular_body==pytest.approx((.05,.18,.22))


@pytest.mark.parametrize("angle, wrapped", [(pi, -pi), (pi + .1, -pi + .1),
                                             (-pi - .1, pi - .1)])
def test_yaw_wrap_uses_native_forward_frame_not_geographic_north(angle, wrapped):
    mapper = LocalNedFeedback.anchor(odom(), pressure(), START)
    sample = odom(START + 100_000_000, parent_heading=angle)
    result = mapper.convert(sample, sample.stamp_ns)
    assert result.yaw_rad == pytest.approx(wrapped)
    swapped_q = replace(sample, orientation_xyzw=tuple(-np.asarray(sample.orientation_xyzw)))
    assert mapper.convert(swapped_q, sample.stamp_ns).yaw_rad == pytest.approx(wrapped)


@pytest.mark.parametrize("reading", [
    GaugePressure(START - 120_000_001, START, SCALE),
    GaugePressure(START + 1, START + 1, SCALE),
    GaugePressure(START - 1, START + 100_000_001, SCALE),
    GaugePressure(START - 1, START - 2, SCALE),
    GaugePressure(START - 1, START, float("nan")),
    GaugePressure(START - 1, START, -1.),
])
def test_bad_pressure_is_never_a_depth_datum(reading):
    with pytest.raises(ValueError):
        LocalNedFeedback.anchor(odom(), reading, START + 100_000_000)


def test_fresh_pressure_already_received_may_have_arrived_after_pose_acquisition():
    reading = pressure(START - 120_000_000, START + 5)
    mapper = LocalNedFeedback.anchor(odom(), reading, START + 5)
    assert mapper.convert(odom(), START + 5).position[2] == pytest.approx(DEPTH)


@pytest.mark.parametrize("changes", [
    {"frame_id": "world_ned"}, {"child_frame_id": "body"}, {"linear_world": (1., 2., float("nan"))},
    {"angular_world": (1., 2., float("inf"))}, {"position": (0., 1.)},
    {"orientation_xyzw": (0., 0., 0., 0.)}, {"stamp_ns": START + 3},
    {"stamp_ns": START - 1},
])
def test_reject_frame_errors_nonfinite_states_and_wrong_epoch(changes):
    mapper = LocalNedFeedback.anchor(odom(), pressure(), START)
    with pytest.raises(ValueError):
        mapper.convert(replace(odom(), **changes), START)


def test_reject_stale_pose_and_undefined_horizontal_forward():
    mapper = LocalNedFeedback.anchor(odom(), pressure(), START)
    with pytest.raises(ValueError, match="stale"):
        mapper.convert(odom(), START + 250_000_001)
    with pytest.raises(ValueError, match="yaw is undefined"):
        mapper.convert(odom(pitch=pi / 2), START)
