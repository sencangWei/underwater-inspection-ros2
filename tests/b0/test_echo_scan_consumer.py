import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
b0_msgs = pytest.importorskip("b0_msgs.msg")
from b0_msgs.msg import SonarScan as RosSonarScan

from b0.adapters.ros2.echo_scan_consumer import EchoScanConsumer
from b0.adapters.ros2.scan_codec import to_ros_message
from b0.adapters.sim_stonefish.echo_adapter import decode_echo_image, echo_profile
from b0.localization.compat import to_legacy_echo_measurements


def _sample_scan():
    profile = echo_profile()
    image = np.zeros((profile.bins, profile.beams), dtype=np.uint8)
    image[214, 0] = 90
    return decode_echo_image(image, stamp_ns=7 * 1_000_000_000 + 123, profile=profile)


def test_echo_scan_consumer_receives_canonical_topic():
    scan = _sample_scan()
    ros_scan = to_ros_message(scan)
    rclpy.init()
    consumer = None
    publisher_node = None
    try:
        hook = []
        consumer = EchoScanConsumer(
            node_name="b0_echo_consumer_test", on_scan=lambda s: hook.append(s))
        publisher_node = rclpy.create_node("b0_echo_consumer_pub")
        publisher = publisher_node.create_publisher(
            RosSonarScan, consumer.topic, 10)
        deadline = time.monotonic() + 5.0
        while consumer.frame_count == 0 and time.monotonic() < deadline:
            publisher.publish(ros_scan)
            rclpy.spin_once(publisher_node, timeout_sec=0.05)
            rclpy.spin_once(consumer.node, timeout_sec=0.05)
        assert consumer.frame_count >= 1
        assert consumer.valid_beams >= 1
        assert consumer.compat_measurements >= 1
        assert len(hook) >= 1
        assert hook[-1].stamp_ns == scan.stamp_ns
        assert len(to_legacy_echo_measurements(hook[-1])) >= 1
    finally:
        if consumer is not None:
            summary = consumer.close()
            assert summary["frames"] >= 1
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
