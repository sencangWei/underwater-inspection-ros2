from pathlib import Path
import sys

import numpy as np
import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from live_pillar_fusion import LocalMap
from live_opti_acoustic_cloud import BEAMS, BINS, FLS, POINT_DTYPE, Image, Odometry, Stamp
from run_b0_live_opti_acoustic import install_sonar


@pytest.fixture
def layer(tmp_path):
    scene = tmp_path/'robot.scn'
    scene.write_text('<scenario><robot/></scenario>')
    with pytest.raises(ValueError):
        LocalMap(scene)
    install_sonar(scene)
    return LocalMap(scene)


def echo(ns):
    image = Image(width=BEAMS, height=BINS, encoding='mono8', step=BEAMS)
    image.header.frame_id = FLS
    image.header.stamp = Stamp(nanosec=ns)
    data = np.zeros((BINS, BEAMS), dtype='u1')
    data[128,64] = 255
    image.data = data.tobytes()
    return image


def odom(ns, x):
    msg = Odometry()
    msg.header.stamp = Stamp(nanosec=ns)
    msg.header.frame_id = 'local_ned'
    msg.child_frame_id = 'bluerov2/base_link'
    msg.pose.pose.position.x = x
    msg.pose.pose.orientation.w = 1.
    return msg


def test_bracket_and_preserve_both_sources(layer):
    layer.pose(10,'a',odom(10,0.))
    layer.image(echo(20))
    point = layer.pending[20][0].copy()
    assert not layer.acoustic and layer.cloud() is None
    layer.pose(30,'a',odom(30,2.))
    point[0] += 1.
    layer.stereo(30,'a',np.empty((0,3)))
    sonar = layer.cloud()
    assert sonar.header.stamp.nanosec == 20
    initial = np.frombuffer(sonar.data,dtype=POINT_DTYPE)
    assert list(initial['source']) == [2]
    for axis,k in enumerate('xyz'):
        np.testing.assert_allclose(initial[k],point[axis],atol=1e-6)
    layer.stereo(30,'a',np.stack([point,point]))
    cloud = layer.cloud()
    rows = np.frombuffer(cloud.data,dtype=POINT_DTYPE)
    assert cloud.header.frame_id == 'stage3_odom'
    assert list(rows['source']) == [1,2]
    for axis,k in enumerate('xyz'):
        np.testing.assert_allclose(rows[k],point[axis],atol=1e-6)


def test_no_extrapolation_or_cross_epoch(layer):
    layer.image(echo(10))
    layer.pose(20,'a',odom(20,1.))
    layer.image(echo(30))
    layer.pose(300_000_020,'a',odom(300_000_020,1.))
    assert layer.counts['without_pose'] == 2 and not layer.acoustic
    with pytest.raises(ValueError):
        layer.pose(400_000_000,'b',odom(400_000_000,1.))
    with pytest.raises(ValueError):
        layer.stereo(30,'b',np.zeros((1,3)))


def test_exact_pose_duplicates_and_malformed_image(layer):
    layer.pose(20,'a',odom(20,1.))
    layer.image(echo(20))
    layer.image(echo(20))
    layer.image(echo(15))
    assert layer.counts['integrated']==1 and layer.counts['out_of_order']==2
    bad = echo(40)
    bad.header.frame_id='wrong'
    with pytest.raises(ValueError):
        layer.image(bad)
    assert layer.last_image==20


def test_only_same_tick_admitted_feedback_reaches_map(layer):
    from live_pillar_fusion import PillarFusion

    # Use a stub for subscriptions but exercise the actual join, including the
    # stereo throttle. The acoustic path needs all admitted high-rate poses.
    class Join(PillarFusion):
        def __init__(self):
            self.local = layer
            self.pairs = {}
            self.last = 0
    node = Join()
    node.receive('pose', odom(100, 1.))
    node.receive('epoch', 'a', 101)
    assert not layer.poses
    node.receive('epoch', 'a', 100)
    node.receive('pose', odom(101, 2.))
    assert list(layer.poses) == [100, 101]
    for stamp in range(102, 202):
        node.receive('pose', odom(stamp, 3.))
    assert len(node.pairs) == 64


def test_archive_keeps_measurement_stamp_and_pose_bracket(layer, tmp_path):
    layer.archive = tmp_path
    layer.pose(10, 'a', odom(10, 0.))
    layer.image(echo(20))
    assert not list(tmp_path.glob('*.npz'))
    layer.pose(30, 'a', odom(30, 2.))
    layer.image(echo(20))
    assert list(tmp_path.glob('*.npz')) == [tmp_path/'20.npz']
    with np.load(tmp_path/'20.npz') as saved:
        np.testing.assert_array_equal(saved['bracket'], [10, 30])
        np.testing.assert_allclose(saved['center'], layer.offset + [1., 0., 0.])
        np.testing.assert_allclose(saved['xyz'], list(layer.acoustic.values()), atol=1e-6)
        assert str(saved['epoch']) == 'a'
    layer.image(echo(40))
    layer.pose(300_000_100, 'a', odom(300_000_100, 2.))
    assert not (tmp_path/'40.npz').exists()


def test_supported_weak_requires_strong_profile_and_local_neighbors():
    from live_pillar_fusion import supported_weak_mask
    xyz = np.zeros((BEAMS, 3))
    xyz[:, 2] = np.linspace(0., 2., BEAMS)
    levels = np.full(BEAMS, 18, dtype='u1')
    levels[[0, 12, 13, 14, 30, 42, 46, -1]] = 5
    levels[29] = 4
    levels[80] = 17
    xyz[42, 0] = .08
    xyz[47, 0] = .08
    assert np.flatnonzero(supported_weak_mask(xyz, levels)).tolist() == [12, 13, 14, 80]
    assert not supported_weak_mask(xyz, np.full_like(levels, 17)).any()
    xyz[:, 2] = 0.
    assert not supported_weak_mask(xyz, levels).any()


def test_enriched_callback_preserves_strong_when_no_support(layer):
    layer.enrich = True
    seen = []
    layer.on_scan = lambda *args: seen.append(args)
    layer.image(echo(20))
    layer.pose(20, 'a', odom(20, 0.))
    assert len(seen) == 1
    stamp, _, strong, weak = seen[0]
    assert stamp == 20 and strong.shape == (1, 3) and weak.shape == (0, 3)
    assert layer.cloud().width == 1


def test_enriched_archive_includes_guarded_free_ray(layer, tmp_path):
    layer.enrich = True
    layer.archive = tmp_path
    layer.pose(10, 'a', odom(10, 0.))
    msg = echo(20)
    data = np.zeros((BINS, BEAMS), dtype='u1')
    data[128, 63:66] = 255
    msg.data = data.tobytes()
    layer.image(msg)
    layer.pose(30, 'a', odom(30, 2.))
    with np.load(tmp_path/'20.npz') as packet:
        assert packet['xyz'].shape == (3, 3)
        assert packet['free_ends'].shape == (1, 3)
        assert np.linalg.norm(packet['free_ends'][0]-packet['center']) < np.linalg.norm(
            packet['xyz'][1]-packet['center'])-.2


def test_native_navigation_saves_rays_without_adding_weak_hits(tmp_path,layer):
    layer.navigation=True
    layer.archive=tmp_path
    msg=echo(20)
    a=np.frombuffer(msg.data,'u1').reshape(BINS,BEAMS).copy()
    a[128,63:66]=255
    msg.data=a.tobytes()
    layer.pose(10,'epoch',odom(10,0.))
    layer.image(msg)
    layer.pose(30,'epoch',odom(30,2.))
    with np.load(tmp_path/'20.npz') as p:
        assert p['xyz'].shape==(3,3)
        assert len(p['free_ends'])==1
        np.testing.assert_allclose(p['body_xyz'],[1.,0.,0.])
        np.testing.assert_allclose(p['forward'],[1.,0.,0.])
    assert not list(tmp_path.glob('weak-*.npy'))


def test_prescan_empty_ping_only_advances_bracketed_pose(layer,tmp_path):
    layer.navigation=True
    layer.archive=tmp_path
    msg=echo(20)
    msg.data=bytes([13])*(BINS*BEAMS)
    layer.pose(10,'epoch',odom(10,0.))
    seen=[]
    layer.on_scan=lambda t,p,xyz:seen.append((t,len(xyz)))
    layer.on_pose_candidate=lambda *args:pytest.fail('empty scan entered pose estimator')
    layer.prescan=True
    layer.image(msg)
    assert not list(tmp_path.glob('*.npz'))
    layer.pose(30,'epoch',odom(30,2.))
    with np.load(tmp_path/'20.npz') as packet:
        assert packet['xyz'].shape==packet['free_ends'].shape==(0,3)
        np.testing.assert_allclose(packet['body_xyz'],[1.,0.,0.])
        assert packet['bracket'].tolist()==[10,30]
    assert seen==[(20,0)] and not layer.acoustic
    assert layer.counts['pose_only']==1 and not layer.counts['integrated']


def test_default_empty_ping_is_not_archived(layer,tmp_path):
    layer.archive=tmp_path
    layer.navigation=True
    msg=echo(20)
    msg.data=bytes(BINS*BEAMS)
    layer.image(msg)
    layer.pose(20,'epoch',odom(20,0.))
    assert not list(tmp_path.glob('*.npz')) and not layer.pending
