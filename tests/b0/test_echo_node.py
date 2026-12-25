import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from sensor_msgs.msg import Image
b0_msgs = pytest.importorskip("b0_msgs.msg")
from b0_msgs.msg import SonarScan as RosSonarScan

from b0.adapters.sim_stonefish.echo_adapter import echo_profile
from b0.adapters.sim_stonefish.echo_node import (
    StonefishEchoSubscription,
    ros_message_to_scan,
)


def test_echo_subscription_publishes_sonar_scan_and_calls_on_scan():
    profile = echo_profile()
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    image[214, 128] = 90
    rclpy.init()
    subscription = None
    publisher_node = None
    receiver_node = None
    try:
        received_hook = []
        subscription = StonefishEchoSubscription(
            node_name="b0_echo_test_sub", on_scan=lambda scan: received_hook.append(scan))

        receiver_node = rclpy.create_node("b0_echo_test_receiver")
        received_msgs = []
        receiver_node.create_subscription(
            RosSonarScan, subscription.scan_topic, received_msgs.append, 10)

        publisher_node = rclpy.create_node("b0_echo_test_pub")
        publisher = publisher_node.create_publisher(Image, subscription.topic, 10)
        msg = Image()
        msg.header.stamp.sec = 7
        msg.header.stamp.nanosec = 123
        msg.header.frame_id = profile.source_frame_id or ""
        msg.height = profile.bins
        msg.width = profile.beams
        msg.encoding = "mono8"
        msg.is_bigendian = 0
        msg.step = profile.beams
        msg.data = image.tobytes()

        deadline = time.monotonic() + 5.0
        while (subscription.frame_count == 0 or not received_msgs) and time.monotonic() < deadline:
            publisher.publish(msg)
            for node in (publisher_node, receiver_node, subscription.node):
                rclpy.spin_once(node, timeout_sec=0.05)

        assert subscription.frame_count >= 1
        assert subscription.valid_beams >= 1
        assert subscription.compat_measurements >= 1
        assert subscription.published_scans >= 1
        assert len(received_hook) >= 1
        assert len(received_msgs) >= 1
        ros_scan = received_msgs[-1]
        assert ros_scan.header.frame_id == "b0_base_link_flu"
        assert ros_scan.header.stamp.sec == 7
        assert ros_scan.header.stamp.nanosec == 123
        assert ros_scan.profile.sensor_id == "echo"
        assert ros_scan.profile.beams == 256
        assert len(ros_scan.ranges_m) == 256
        assert len(ros_scan.azimuth_rad) == 256
        assert len(ros_scan.elevation_rad) == 256
        assert len(ros_scan.intensities) == 256
        roundtrip = ros_message_to_scan(ros_scan)
        assert roundtrip.sensor_id == "echo"
        assert roundtrip.stamp_ns == 7 * 1_000_000_000 + 123
        assert roundtrip.profile is not None
        assert roundtrip.profile.mount_xyz_m == pytest.approx((0.24, 0.0, -0.04), abs=1e-6)
        assert np.isfinite(roundtrip.ranges_m[128])
        assert np.isnan(roundtrip.ranges_m[0])
    finally:
        if subscription is not None:
            summary = subscription.close()
            assert summary["frames"] >= 1
            assert summary["published_scans"] >= 1
        if receiver_node is not None:
            receiver_node.destroy_node()
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
