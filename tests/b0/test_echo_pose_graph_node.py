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
        assert transform.header.frame_id == "stage3_echo_map"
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
