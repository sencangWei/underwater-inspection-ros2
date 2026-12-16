from collections import Counter, OrderedDict
from types import SimpleNamespace

import numpy as np
import pytest
from builtin_interfaces.msg import Time as Stamp
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header

from stage3.live_opti_acoustic_cloud import (
    ACOUSTIC_COLOR, BEAMS, BINS, DIRECTIONS, FLS, MAP, MAX_GAP_NS, MAX_RANGE,
    MIN_RANGE, VOXEL_M, LiveCloud, build_cloud, decode_fls, downsample_into, optical_points, pose_at, sonar_mount,
)


def native_image(data=None, stamp=5):
    image = Image(header=Header(stamp=Stamp(sec=stamp), frame_id=FLS),
                  width=BEAMS, height=BINS, encoding='8UC1', step=BEAMS)
    image.data = np.zeros((BINS, BEAMS), dtype='u1').tobytes() if data is None else data.tobytes()
    return image


def test_decode_observed_endpoints_and_ignore_weak_returns():
    data = np.zeros((BINS, BEAMS), dtype='u1')
    data[BINS-5, 0] = 80
    data[90, 1] = 17
    data[2, -1] = 18
    near = MIN_RANGE + 4.5*(MAX_RANGE-MIN_RANGE)/BINS
    far = MIN_RANGE + (BINS-2-.5)*(MAX_RANGE-MIN_RANGE)/BINS
    assert decode_fls(native_image(data)) == pytest.approx(
        np.stack((near*DIRECTIONS[0], far*DIRECTIONS[-1])))
    assert decode_fls(native_image()).shape == (0, 3)
    assert DIRECTIONS[0, 0] < 0 < DIRECTIONS[-1, 0]


def test_bad_native_frame_and_missing_stamp_are_not_projected():
    frame = native_image()
    frame.header.frame_id = 'wrong'
    with pytest.raises(ValueError, match='header'):
        decode_fls(frame)
    with pytest.raises(ValueError, match='header'):
        decode_fls(native_image(stamp=0))


def test_mount_matches_native_stonefish_optical_axes(tmp_path):
    snapshot = tmp_path/'robot.scn'
    snapshot.write_text('''<scenario><robot>
    <sensor name="optical_acoustic_fls" type="fls">
      <specs beams="128" bins="256" horizontal_fov="90" vertical_fov=".8"/>
      <settings range_min=".3" range_max="6.0"/>
      <origin xyz=".25 .1 .15" rpy="0 -1.047197551196598 -1.570796326794897"/>
      <link name="base_link"/>
    </sensor></robot></scenario>''')
    p, r = sonar_mount(snapshot)
    # Scene mount faces to starboard with 30° depression. Positive fan angle
    # slopes farther down a vertical wall, and FLU reverses right and down.
    assert p == pytest.approx((.25, -.1, -.15))
    assert r.apply([0, 0, 1]) == pytest.approx((0, -np.sqrt(3)/2, -.5))
    assert r.apply([1, 0, 0]) == pytest.approx((0, .5, -np.sqrt(3)/2))


def test_pose_uses_only_bounded_two_sided_interpolation():
    lo = 1_000_000_000
    hi = lo + 100_000_000
    poses = OrderedDict([(lo, (np.zeros(3), Rotation.identity())),
                         (hi, (np.array([2., 0., 0.]), Rotation.from_euler('z', np.pi/2)))])
    assert pose_at(poses, lo-1) is None
    assert pose_at(poses, hi+1) is None
    assert pose_at(poses, lo)[2] == (lo, lo)
    p, r, ticks = pose_at(poses, (lo+hi)//2)
    assert p == pytest.approx((1., 0., 0.))
    assert r.apply((1., 0., 0.)) == pytest.approx((np.sqrt(.5), np.sqrt(.5), 0.))
    assert ticks == (lo, hi)
    poses[hi+MAX_GAP_NS+1] = poses[hi]
    assert pose_at(poses, hi+MAX_GAP_NS//2) is None


def test_integration_waits_for_admitted_pose_and_never_populates_in_long_gap():
    lo = 1_000_000_000
    tick = lo + 50_000_000
    r = Rotation.identity()
    state = SimpleNamespace(poses=OrderedDict([(lo, (np.zeros(3), r))]),
                            pending=OrderedDict([(tick, np.array([[2., 0., 0.]]))]),
                            voxels={}, counts=Counter(), fls_source_ns=0,voxel_m=VOXEL_M)
    LiveCloud.integrate(state)
    assert tick in state.pending and not state.voxels
    state.poses[tick+50_000_000] = (np.array([2., 0., 0.]), r)
    LiveCloud.integrate(state)
    assert not state.pending and state.fls_source_ns == tick
    assert np.asarray(list(state.voxels.values())) == pytest.approx(np.array([[3., 0., 0.]]))
    assert state.fls_pose_bracket == (lo, tick+50_000_000)
    state.pending[tick+100_000_000] = np.array([[9., 0., 0.]])
    state.poses[tick+50_000_000+MAX_GAP_NS+1] = (np.zeros(3), r)
    LiveCloud.integrate(state)
    assert len(state.voxels) == 1 and state.counts['fls_without_pose'] == 1


def test_pointcloud_contains_standard_rgb_and_source_labels():
    xyz = np.array([[.12, .14, .16], [2., 3., 4.]], dtype='f4')
    rgb = [0x123456, ACOUSTIC_COLOR]
    msg = build_cloud(MAP, 4_000_000_084, xyz, rgb, [1, 2])
    assert msg.header.frame_id == MAP and msg.header.stamp.nanosec == 84
    assert (msg.width, msg.height, msg.point_step, msg.row_step) == (2, 1, 20, 40)
    assert [field.name for field in msg.fields] == ['x', 'y', 'z', 'rgb', 'source']
    assert list(read_points(msg, field_names=('source',))['source']) == [1, 2]
    unraveled, recovered = optical_points(msg)
    assert np.array_equal(unraveled, xyz)
    assert recovered.tolist() == rgb


def test_finer_voxels_retain_real_endpoints_without_interpolation():
    xyz=np.array([[.01,.01,.01],[.04,.01,.01]])
    coarse,fine={},{}
    downsample_into(coarse,xyz)
    downsample_into(fine,xyz,.025)
    assert len(coarse)==1 and len(fine)==2
    assert np.array_equal(np.asarray(list(fine.values())),xyz)
