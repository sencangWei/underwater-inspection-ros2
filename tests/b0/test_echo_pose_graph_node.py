import math
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
b0_msgs = pytest.importorskip("b0_msgs.msg")

from b0_msgs.msg import SonarScan as RosSonarScan
from b0.adapters.ros2.echo_pose_graph_node import EchoPoseGraphNode
from b0.adapters.ros2.scan_codec import to_ros_message
from b0.contracts import SensorProfile, SonarScan
from b0.localization.echo_pose_graph import (
    EchoPoseGraphConfig,
    invert_pose,
    transform_points,
)
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


def _rectangle_world():
    points = []
    for value in np.linspace(-2.0, 2.0, 41):
        points.extend(([value, -1.5], [value, 1.5], [-2.0, value], [2.0, value]))
    return np.unique(np.asarray(points, dtype=float), axis=0)


def _scan_message(stamp_ns, points, profile):
    xy = np.asarray(points, dtype=float).reshape(-1, 2)
    ranges = np.linalg.norm(xy, axis=1)
    azimuth = np.arctan2(xy[:, 1], xy[:, 0])
    scan = SonarScan(
        sensor_id="echo",
        stamp_ns=int(stamp_ns),
        frame_id="body",
        ranges_m=ranges,
        azimuth_rad=azimuth,
        elevation_rad=np.zeros(len(xy)),
        intensities=np.full(len(xy), 100.0),
        profile=profile,
    )
    return to_ros_message(scan)


def _odom_message(stamp_ns, pose):
    msg = Odometry()
    msg.header.frame_id = "stage3_odom"
    msg.header.stamp.sec = int(stamp_ns) // 1_000_000_000
    msg.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000
    msg.child_frame_id = "stage3_base_link"
    msg.pose.pose.position.x = float(pose[0])
    msg.pose.pose.position.y = float(pose[1])
    msg.pose.pose.position.z = 0.0
    yaw = float(pose[2])
    msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
    msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
    return msg


def test_echo_pose_graph_node_publishes_map_to_odom_correction():
    world = _rectangle_world()
    profile = SensorProfile(
        sensor_id="echo",
        sensor_type="fls",
        topic="/test/echo",
        frame_id="body",
        beams=len(world),
        mount_xyz_m=(0.0, 0.0, 0.0),
    )
    true_source_pose = np.array([0.35, -0.15, 0.2])
    raw_source_pose = np.array([0.40, -0.12, 0.24])
    config = EchoPoseGraphConfig(
        keyframe_stride=1,
        min_points_per_keyframe=10,
        icp_min_inliers=25,
        loop_radius_m=0.8,
        loop_min_time_gap_s=25.0,
        loop_max_translation_correction_m=0.12,
        loop_max_rotation_correction_rad=0.08,
        odom_xy_sigma_m=0.05,
        odom_yaw_sigma_rad=0.05,
        loop_xy_sigma_m=0.02,
        loop_yaw_sigma_rad=0.02,
    )
    scan_topic = "/b0/test/echo_pose_graph/scan"
    odom_topic = "/b0/test/echo_pose_graph/odom"
    tf_topic = "/b0/test/echo_pose_graph/map_to_odom"
    rclpy.init()
    node = None
    publisher_node = None
    receiver_node = None
    try:
        node = EchoPoseGraphNode(
            node_name="b0_echo_pose_graph_test",
            scan_topic=scan_topic,
            odom_topic=odom_topic,
            tf_topic=tf_topic,
            config=config,
        )
        publisher_node = rclpy.create_node("b0_echo_pose_graph_test_pub")
        receiver_node = rclpy.create_node("b0_echo_pose_graph_test_recv")
        received = []
        receiver_node.create_subscription(TFMessage, tf_topic, received.append, 10)
        scan_pub = publisher_node.create_publisher(RosSonarScan, scan_topic, 10)
        odom_pub = publisher_node.create_publisher(Odometry, odom_topic, 10)

        stamp0 = 1_000_000_000
        stamp1 = 31_000_000_000
        scan0 = _scan_message(stamp0, world, profile)
        scan1 = _scan_message(
            stamp1, transform_points(invert_pose(true_source_pose), world), profile)
        odom0 = _odom_message(stamp0, np.zeros(3))
        odom1 = _odom_message(stamp1, raw_source_pose)

        deadline = time.monotonic() + 5.0
        while len(node.tracker.keyframes) < 1 and time.monotonic() < deadline:
            odom_pub.publish(odom0)
            scan_pub.publish(scan0)
            for item in (publisher_node, receiver_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.05)
        assert len(node.tracker.keyframes) >= 1

        while time.monotonic() < deadline:
            odom_pub.publish(odom1)
            scan_pub.publish(scan1)
            for item in (publisher_node, receiver_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.05)
            if (node.tracker.optimizations >= 1 and received
                    and any(abs(msg.transforms[0].transform.translation.x) > 1e-4
                            for msg in received if msg.transforms)):
                break

        assert len(node.tracker.keyframes) == 2
        assert len(node.tracker.closures) == 1
        assert node.tracker.optimizations >= 1
        assert received
        last = received[-1]
        assert len(last.transforms) == 1
        transform = last.transforms[0]
        assert isinstance(transform, TransformStamped)
        assert transform.header.frame_id == "stage3_map"
        assert transform.child_frame_id == "stage3_odom"
        assert transform.header.stamp.sec == 31
        assert abs(transform.transform.translation.z) < 1e-9
        assert node.gate_rejections == 0
        assert node.decode_errors == 0
        assert node.missing_pose == 0
    finally:
        if node is not None:
            summary = node.close()
            assert summary["scans"] == 2
            assert summary["keyframes"] == 2
            assert summary["selected_closures"] == 1
            assert summary["correction_publishes"] >= 1
        if receiver_node is not None:
            receiver_node.destroy_node()
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_echo_pose_graph_node_adds_rtab_user_closure_link():
    rtab_info_mod = pytest.importorskip("rtabmap_msgs.msg")
    rtab_srv_mod = pytest.importorskip("rtabmap_msgs.srv")
    Info = rtab_info_mod.Info
    AddLink = rtab_srv_mod.AddLink
    world = _rectangle_world()
    profile = SensorProfile(
        sensor_id="echo", sensor_type="fls", topic="/test/echo2",
        frame_id="body", beams=len(world), mount_xyz_m=(0.0, 0.0, 0.0))
    true_source_pose = np.array([0.35, -0.15, 0.2])
    raw_source_pose = np.array([0.40, -0.12, 0.24])
    config = EchoPoseGraphConfig(
        keyframe_stride=1, min_points_per_keyframe=10, icp_min_inliers=25,
        loop_radius_m=0.8, loop_min_time_gap_s=25.0,
        loop_max_translation_correction_m=0.12,
        loop_max_rotation_correction_rad=0.08,
        odom_xy_sigma_m=0.05, odom_yaw_sigma_rad=0.05,
        loop_xy_sigma_m=0.02, loop_yaw_sigma_rad=0.02)
    scan_topic = "/b0/test/echo_pose_graph/scan2"
    odom_topic = "/b0/test/echo_pose_graph/odom2"
    tf_topic = "/b0/test/echo_pose_graph/map_to_odom2"
    info_topic = "/b0/test/echo_pose_graph/rtab_info"
    service_name = "/b0/test/echo_pose_graph/rtab_add_link"
    rclpy.init()
    node = publisher_node = service_node = None
    try:
        node = EchoPoseGraphNode(
            node_name="b0_echo_pose_graph_link_test",
            scan_topic=scan_topic, odom_topic=odom_topic, tf_topic=tf_topic,
            config=config, rtab_add_link=True, rtab_info_topic=info_topic,
            rtab_add_link_service=service_name,
            rtab_node_time_tolerance_s=0.05)
        publisher_node = rclpy.create_node("b0_echo_pose_graph_link_test_pub")
        service_node = rclpy.create_node("b0_echo_pose_graph_link_test_srv")
        received = []
        service_node.create_service(
            AddLink, service_name,
            lambda request, response: (received.append(request), response)[1])
        scan_pub = publisher_node.create_publisher(RosSonarScan, scan_topic, 10)
        odom_pub = publisher_node.create_publisher(Odometry, odom_topic, 10)
        info_pub = publisher_node.create_publisher(Info, info_topic, 10)

        def info_msg(stamp_ns, ref_id):
            msg = Info()
            msg.header.stamp.sec = int(stamp_ns) // 1_000_000_000
            msg.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000
            msg.ref_id = int(ref_id)
            return msg

        stamp0, stamp1 = 1_000_000_000, 31_000_000_000
        scan_pub.publish(_scan_message(stamp0, world, profile))
        scan_pub.publish(_scan_message(
            stamp1, transform_points(invert_pose(true_source_pose), world), profile))
        odom_pub.publish(_odom_message(stamp0, np.zeros(3)))
        source = _odom_message(stamp1, raw_source_pose)
        source.pose.pose.position.z = -1.96555
        odom_pub.publish(source)
        deadline = time.monotonic() + 6.0
        published_stamps = set()
        while time.monotonic() < deadline and not received:
            for msg_stamp, ref_id in ((stamp0, 1), (stamp1, 2), (31_500_000_000, 3)):
                if msg_stamp not in published_stamps:
                    info_pub.publish(info_msg(msg_stamp, ref_id))
                    published_stamps.add(msg_stamp)
            for item in (publisher_node, service_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.03)
        assert received
        request = received[0]
        assert request.link.from_id == 2
        assert request.link.to_id == 1
        assert request.link.type == 4
        expected = invert_pose(true_source_pose)
        assert request.link.transform.translation.x == pytest.approx(expected[0], abs=0.03)
        assert request.link.transform.translation.y == pytest.approx(expected[1], abs=0.03)
        assert request.link.transform.translation.z == pytest.approx(1.96555)
    finally:
        if node is not None:
            summary = node.close()
            assert summary["rtab_add_link"] is True
            assert summary["rtab_links_sent"] >= 1
        for item in (service_node, publisher_node):
            if item is not None:
                item.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_echo_pose_graph_node_merges_extra_omni_scan_topic():
    world = _rectangle_world()
    profile = SensorProfile(
        sensor_id="echo", sensor_type="fls", topic="/test/echo3",
        frame_id="body", beams=len(world), mount_xyz_m=(0.0, 0.0, 0.0))
    extra_profile = SensorProfile(
        sensor_id="omniscan3d_port", sensor_type="sonar",
        topic="/test/omni3", frame_id="body", beams=3,
        mount_xyz_m=(0.0, 0.0, 0.0))
    scan_topic = "/b0/test/echo_pose_graph/scan3"
    extra_topic = "/b0/test/echo_pose_graph/omni3"
    odom_topic = "/b0/test/echo_pose_graph/odom3"
    tf_topic = "/b0/test/echo_pose_graph/map_to_odom3"
    config = EchoPoseGraphConfig(
        keyframe_stride=1, min_points_per_keyframe=5)
    rclpy.init()
    node = publisher_node = None
    try:
        node = EchoPoseGraphNode(
            node_name="b0_echo_pose_graph_extra_test",
            scan_topic=scan_topic, odom_topic=odom_topic, tf_topic=tf_topic,
            config=config, extra_scan_topics=(extra_topic,),
            extra_scan_sync_tolerance_s=0.05, extra_scan_wait_s=0.05)
        publisher_node = rclpy.create_node("b0_echo_pose_graph_extra_pub")
        scan_pub = publisher_node.create_publisher(RosSonarScan, scan_topic, 10)
        extra_pub = publisher_node.create_publisher(RosSonarScan, extra_topic, 10)
        odom_pub = publisher_node.create_publisher(Odometry, odom_topic, 10)
        stamp0, stamp1 = 1_000_000_000, 2_000_000_000
        extra_points = np.array([[1.0, 0.0], [2.0, 0.0], [3.0, 0.0]])
        for stamp in (stamp0, stamp1):
            scan_pub.publish(_scan_message(stamp, world, profile))
            extra_pub.publish(_scan_message(stamp + 20_000_000, extra_points, extra_profile))
            odom_pub.publish(_odom_message(stamp, np.zeros(3)))
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and len(node.tracker.keyframes) < 2:
            for item in (publisher_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.03)
        assert len(node.tracker.keyframes) == 2
        assert node.extra_scan_stats[extra_topic]["matched"] >= 2
        assert node.extra_scan_stats[extra_topic]["points"] >= 6
        assert len(node.tracker.keyframes[0].points_xy_m) >= len(world)
    finally:
        if node is not None:
            node.close()
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_mapping_pose_interpolates_depth_and_body_up_at_rtab_time():
    from b0.adapters.ros2.echo_pose_graph_node import _mapping_pose

    node = object.__new__(EchoPoseGraphNode)
    node._odom_stamps = [100_000_000, 200_000_000]
    node._odom_poses = []
    for i, tick in enumerate(node._odom_stamps):
        msg = _odom_message(tick, np.array([i, 2 * i, 0.]))
        msg.pose.pose.position.z = -3. - i
        msg.pose.pose.orientation.y = math.sin(0.1)
        msg.pose.pose.orientation.w = math.cos(0.1)
        node._odom_poses.append(_mapping_pose(msg))
    np.testing.assert_allclose(node._odom_at(150_000_000),
                               [.5, 1., 0., -3.5, -math.sin(.2), 0., math.cos(.2)])
    assert node._odom_at(100_000_000)[3] == -3.
    assert node._odom_at(205_000_000) is None
    node._odom_stamps[-1] = 400_000_000
    assert node._odom_at(150_000_000) is None


def test_relocalization_stamp_follows_the_last_safe_solution(monkeypatch):
    from types import SimpleNamespace

    rclpy.init()
    node = EchoPoseGraphNode()
    evidence, poses = [], []
    try:
        update = SimpleNamespace(keyframe_index=0, correction=None)
        tracker = SimpleNamespace(closures=[], add_scan=lambda *_: update)
        with monkeypatch.context() as patch:
            patch.setattr(node, "tracker", tracker)
            patch.setattr(node, "_odom_at", lambda _: np.zeros(3))
            patch.setattr("b0.adapters.ros2.echo_pose_graph_node.echo_scan_to_xy_points",
                          lambda *_: _rectangle_world())
            patch.setattr(node, "_reloc_publisher", SimpleNamespace(publish=evidence.append))
            patch.setattr(node, "_tf_publisher", SimpleNamespace(publish=poses.append))

            def scan(stamp, x, *edges):
                tracker.closures.extend(SimpleNamespace(relocalization=v) for v in edges)
                update.correction = SimpleNamespace(pose=[x, 0., 0.], loop_count=len(tracker.closures))
                node._process_scan(SimpleNamespace(stamp_ns=stamp), 0)

            scan(1, 0.)
            scan(2, .1, False)
            scan(3, .2, False, True)
            scan(4, .2)
            scan(5, 10., False)
            scan(6, .1, False)
            assert [m.data for m in evidence] == [3, 4, 5]
            assert [m.transforms[0].transform.translation.x for m in poses] == [
                0., .1, .2, .2, .2, .1]
            assert node.gate_rejections == 1
    finally:
        node.close()
        rclpy.shutdown()
