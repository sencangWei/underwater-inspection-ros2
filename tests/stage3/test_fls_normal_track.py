from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from fls_normal_track import NormalTrack


def profile(x, y):
    return np.column_stack((np.full(30,x), np.full(30,y), np.linspace(-1,0,30)))


def wall():
    track = NormalTrack()
    for k,y in enumerate(np.linspace(-.2,.2,21)):
        assert track.observe(k*250_000_000,'a',profile(1.,y)) == 'new_surface'
    return track


def test_revisit_changes_only_normal_and_never_rewrites_reference():
    track = wall()
    old = np.array([xy for _,xy in track.reference])
    for k in range(20):
        track.observe(20_000_000_000+k*250_000_000,'a',profile(1.05,.03))
    assert -.051 <= track.shift[0] < -.035
    assert abs(track.shift[1]) < 1e-10
    np.testing.assert_array_equal(old,np.array([xy for _,xy in track.reference]))


def test_no_update_for_gap_epoch_reset_or_rank_deficient_ping():
    track = wall()
    for k in (20,21,22):
        assert track.observe(k*10**9,'a',profile(1.05,0)) == 'collecting'
    assert track.observe(23*10**9,'a',profile(1.,0)[:4]) == 'no_vertical_profile'
    np.testing.assert_array_equal(track.shift,[0,0])
    with pytest.raises(ValueError):
        track.observe(23*10**9,'a',profile(1.,0))
    with pytest.raises(ValueError):
        track.observe(24*10**9,'b',profile(1.,0))


def test_candidate_pose_does_not_mutate_mapping_pose(tmp_path):
    pytest.importorskip('rclpy')
    from live_pillar_fusion import PillarFusion
    received = []
    node = SimpleNamespace(normal_track=wall(), archive=tmp_path,
                           candidate_output=SimpleNamespace(publish=received.append))
    p = np.array([2.,3.,-4.])
    for k in range(3):
        PillarFusion.publish_candidate(node,20_000_000_000+k*250_000_000,'a',
                                       p,Rotation.identity(),profile(1.05,0))
    np.testing.assert_array_equal(p,[2,3,-4])
    msg = received[-1]
    assert msg.header.stamp.nanosec == 500_000_000
    assert msg.pose.position.x == pytest.approx(1.995)
    assert msg.pose.position.y == 3. and msg.pose.position.z == -4.
    assert msg.pose.orientation.w == 1.


def test_revisit_heading_and_candidate_node(tmp_path,monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from local_passage_pilot import revisit_angle
    from live_pillar_fusion import PillarFusion
    from run_b0_live_opti_acoustic import install_sonar
    from xml.etree import ElementTree as ET

    assert [revisit_angle(t) for t in (0,4,12,20,24,30)] == [0,.13,-.13,.13,0,0]
    assert revisit_angle(2) == pytest.approx(revisit_angle(18))
    conf=tmp_path/'config_snapshot'
    conf.mkdir()
    (conf/'fls-normal-candidate').touch()
    scene=conf/'robot.scn'
    root=ET.Element('scenario')
    robot=ET.SubElement(root,'robot')
    for side,x in [('left',0),('right',.12)]:
        sensor=ET.SubElement(robot,'sensor',name='camera_'+side,type='camera')
        ET.SubElement(sensor,'link',name='base_link')
        ET.SubElement(sensor,'origin',xyz=f'{x} 0 0',rpy='0 0 0')
    ET.ElementTree(root).write(scene)
    install_sonar(scene)
    monkeypatch.setenv('ROS_DOMAIN_ID','219')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    rclpy.init(args=[])
    try:
        node=PillarFusion(tmp_path)
        try:
            assert node.local.on_pose_candidate == node.publish_candidate
            assert node.candidate_output.topic_name == '/stage3/pillar/fls_candidate_pose'
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
