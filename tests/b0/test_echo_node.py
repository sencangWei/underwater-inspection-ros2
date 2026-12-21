import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from sensor_msgs.msg import Image

from b0.adapters.sim_stonefish.echo_adapter import echo_profile
from b0.adapters.sim_stonefish.echo_node import StonefishEchoSubscription


def test_echo_subscription_decodes_published_image():
    profile = echo_profile()
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    image[214, 128] = 90
    rclpy.init(args=["--ros-args", "-r", "__node:=b0_echo_test_pub"])
    subscription = None
    publisher_node = None
    try:
        subscription = StonefishEchoSubscription(node_name="b0_echo_test_sub")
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
        while subscription.frame_count == 0 and time.monotonic() < deadline:
            publisher.publish(msg)
            rclpy.spin_once(publisher_node, timeout_sec=0.05)
            rclpy.spin_once(subscription.node, timeout_sec=0.05)
        assert subscription.frame_count >= 1
        assert subscription.valid_beams >= 1
        assert subscription.compat_measurements >= 1
    finally:
        if subscription is not None:
            summary = subscription.close()
            assert summary["frames"] >= 1
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
