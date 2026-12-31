import math
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

from b0.adapters.ros2.unified_map_tf_node import UnifiedMapTfNode
from b0.localization.map_frame_fusion import MapFusionConfig


def _tf_message(parent, child, x, y, z=0.0, yaw=0.0, stamp_ns=1_000_000_000):
    msg = TFMessage()
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    tf.header.stamp.sec = int(stamp_ns) // 1_000_000_000
    tf.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000
    tf.transform.translation.x = float(x)
    tf.transform.translation.y = float(y)
    tf.transform.translation.z = float(z)
    tf.transform.rotation.z = math.sin(yaw * 0.5)
    tf.transform.rotation.w = math.cos(yaw * 0.5)
    msg.transforms = [tf]
    return msg


def _yaw(msg):
    q = msg.transforms[0].transform.rotation
    return math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)


def test_unified_map_tf_node_fuses_and_publishes_canonical_stage3_map():
    rtab_topic = "/b0/test/unified_map/rtab_tf"
    echo_topic = "/b0/test/unified_map/echo_tf"
    out_topic = "/b0/test/unified_map/live_tf"
    rclpy.init()
    node = None
    publisher_node = None
    receiver_node = None
    try:
        node = UnifiedMapTfNode(
            node_name="b0_unified_map_tf_test",
            rtab_tf_topic=rtab_topic,
            echo_tf_topic=echo_topic,
            out_tf_topic=out_topic,
            config=MapFusionConfig(echo_weight=0.5, max_discrepancy_translation_m=0.5,
                                max_discrepancy_rotation_rad=0.5),
        )
        publisher_node = rclpy.create_node("b0_unified_map_tf_test_pub")
        receiver_node = rclpy.create_node("b0_unified_map_tf_test_recv")
        received = []
        receiver_node.create_subscription(TFMessage, out_topic, received.append, 10)
        rtab_pub = publisher_node.create_publisher(TFMessage, rtab_topic, 10)
        echo_pub = publisher_node.create_publisher(TFMessage, echo_topic, 10)
        rtab_msg = _tf_message(
            "stage3_map", "stage3_odom", 0.2, 0.0, z=-0.03, yaw=0.02,
            stamp_ns=5_000_000_000)
        echo_msg = _tf_message(
            "stage3_map", "stage3_odom", 0.0, 0.1, yaw=-0.02,
            stamp_ns=5_000_000_000)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            echo_pub.publish(echo_msg)
            rtab_pub.publish(rtab_msg)
            for item in (publisher_node, receiver_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.05)
            fused = [
                msg for msg in received
                if msg.transforms
                and abs(msg.transforms[0].transform.translation.x - 0.1) < 1e-3
                and abs(msg.transforms[0].transform.translation.y - 0.05) < 1e-3
            ]
            if fused and node.published >= 1:
                break

        fused = [
            msg for msg in received
            if msg.transforms
            and abs(msg.transforms[0].transform.translation.x - 0.1) < 1e-3
            and abs(msg.transforms[0].transform.translation.y - 0.05) < 1e-3
        ]
        assert fused
        transform = fused[-1].transforms[0]
        assert transform.header.frame_id == "stage3_map"
        assert transform.child_frame_id == "stage3_odom"
        assert transform.header.stamp.sec == 5
        assert transform.transform.translation.z == pytest.approx(-0.03)
        assert _yaw(fused[-1]) == pytest.approx(0.0, abs=1e-6)
        assert node.source_counts.get("fused", 0) >= 1

        spike_msg = _tf_message(
            "stage3_map", "stage3_odom", 0.2, -0.3, z=-0.03, yaw=0.02,
            stamp_ns=6_000_000_000)
        published_before = node.published
        spike_deadline = time.monotonic() + 1.0
        while node.published == published_before and time.monotonic() < spike_deadline:
            rtab_pub.publish(spike_msg)
            for item in (publisher_node, receiver_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.05)
        assert node.rtab_step_rejections >= 1
        held = received[-1].transforms[0]
        assert held.transform.translation.x == pytest.approx(0.1, abs=1e-3)
        assert held.transform.translation.y == pytest.approx(0.05, abs=1e-3)
        # Persistent consistent jump is accepted after 3 updates (no freeze).
        persistent = _tf_message(
            "stage3_map", "stage3_odom", 0.2, -0.3, z=-0.03, yaw=0.02,
            stamp_ns=7_000_000_000)
        for _ in range(5):
            rtab_pub.publish(persistent)
            for item in (publisher_node, receiver_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.05)
        accepted = [
            msg for msg in received
            if msg.transforms
            and abs(msg.transforms[0].transform.translation.x - 0.1) < 1e-3
            and abs(msg.transforms[0].transform.translation.y + 0.1) < 1e-3
        ]
        assert accepted
    finally:
        if node is not None:
            summary = node.close()
            assert summary["frame_pair"] == ["stage3_map", "stage3_odom"]
            assert summary["published"] >= 1
            assert summary["rtab_messages"] >= 1
            assert summary["echo_messages"] >= 1
        if receiver_node is not None:
            receiver_node.destroy_node()
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_unified_map_tf_node_accepts_persistent_rtab_only_out_of_gate():
    rtab_topic = "/b0/test/unified_map_gate/rtab_tf"
    echo_topic = "/b0/test/unified_map_gate/echo_tf"
    out_topic = "/b0/test/unified_map_gate/live_tf"
    rclpy.init()
    node = publisher_node = receiver_node = None
    try:
        node = UnifiedMapTfNode(
            node_name="b0_unified_map_tf_gate_test",
            rtab_tf_topic=rtab_topic, echo_tf_topic=echo_topic,
            out_tf_topic=out_topic, config=MapFusionConfig(echo_weight=0.0))
        publisher_node = rclpy.create_node("b0_unified_map_tf_gate_pub")
        receiver_node = rclpy.create_node("b0_unified_map_tf_gate_recv")
        received = []
        receiver_node.create_subscription(TFMessage, out_topic, received.append, 10)
        rtab_pub = publisher_node.create_publisher(TFMessage, rtab_topic, 10)

        def spin(msg, count):
            for _ in range(count):
                rtab_pub.publish(msg)
                for item in (publisher_node, receiver_node, node.node):
                    rclpy.spin_once(item, timeout_sec=0.03)

        spin(_tf_message("stage3_map", "stage3_odom", 0.0, 0.0,
                         stamp_ns=1_000_000_000), 4)
        assert node.source_counts.get("rtab_only", 0) >= 1
        out_of_gate = _tf_message("stage3_map", "stage3_odom", 0.8, 0.0,
                                  stamp_ns=2_000_000_000)
        accepted = []
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and not accepted:
            spin(out_of_gate, 1)
            accepted = [
                m for m in received
                if m.transforms
                and abs(m.transforms[0].transform.translation.x - 0.8) < 1e-3
            ]
        assert node.source_gate_rejections >= 1
        assert accepted
    finally:
        if node is not None:
            node.close()
        for item in (receiver_node, publisher_node):
            if item is not None:
                item.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_unified_map_tf_node_falls_back_to_rtab_when_echo_update_expires():
    rtab_topic = "/b0/test/unified_map_expire/rtab_tf"
    echo_topic = "/b0/test/unified_map_expire/echo_tf"
    out_topic = "/b0/test/unified_map_expire/live_tf"
    rclpy.init()
    node = publisher_node = None
    try:
        node = UnifiedMapTfNode(
            node_name="b0_unified_map_tf_expire_test",
            rtab_tf_topic=rtab_topic, echo_tf_topic=echo_topic,
            out_tf_topic=out_topic,
            config=MapFusionConfig(echo_weight=1.0),
            max_echo_update_age_s=0.2)
        publisher_node = rclpy.create_node("b0_unified_map_tf_expire_pub")
        rtab_pub = publisher_node.create_publisher(TFMessage, rtab_topic, 10)
        echo_pub = publisher_node.create_publisher(TFMessage, echo_topic, 10)
        rtab_msg = _tf_message("stage3_map", "stage3_odom", 0.02, 0.0,
                               stamp_ns=10_000_000_000)
        echo_msg = _tf_message("stage3_map", "stage3_odom", 0.10, 0.10,
                               stamp_ns=10_000_000_000)
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and node.source_counts.get("fused", 0) < 1:
            echo_pub.publish(echo_msg)
            rtab_pub.publish(rtab_msg)
            for item in (publisher_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.03)
        assert node.source_counts.get("fused", 0) >= 1
        assert node._last_fused_pose is not None
        assert node._last_fused_pose[0] == pytest.approx(0.10, abs=1e-3)
        time.sleep(0.3)
        rtab_before = node.published
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and node.stale_echo_update_publishes < 1:
            rtab_pub.publish(_tf_message("stage3_map", "stage3_odom", 0.02, 0.0,
                                         stamp_ns=11_000_000_000))
            for item in (publisher_node, node.node):
                rclpy.spin_once(item, timeout_sec=0.03)
        assert node.published > rtab_before
        assert node.stale_echo_update_publishes >= 1
        assert node.source_counts.get("rtab_only", 0) >= 1
        assert node._last_fused_pose[0] == pytest.approx(0.02, abs=1e-3)
    finally:
        if node is not None:
            summary = node.close()
            assert summary["max_echo_update_age_s"] == 0.2
            assert summary["stale_echo_update_publishes"] >= 1
        if publisher_node is not None:
            publisher_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_relocalization_proof_is_scoped_to_the_current_echo_stamp():
    from std_msgs.msg import Int64
    rclpy.init()
    node = UnifiedMapTfNode(config=MapFusionConfig(echo_weight=0., trusted_echo_relocalization=True))
    try:
        def echo(stamp):
            node._on_echo(_tf_message("stage3_map", "stage3_odom", .2, 0., stamp_ns=stamp))
        def publish(stamp):
            node._on_rtab(_tf_message("stage3_map", "stage3_odom", 0., 0., stamp_ns=stamp))
        echo(10)
        publish(10)
        assert node.source_counts == {"rtab_only": 1}
        node._on_relocalization(Int64(data=10))
        publish(11)
        assert node.source_counts["trusted_echo_selected"] == 1
        echo(12)
        node._on_relocalization(Int64(data=10))
        publish(12)
        assert node.source_counts["rtab_only"] == 2
        node._on_relocalization(Int64(data=13))
        echo(13)
        publish(14)
        assert node.source_counts["trusted_echo_selected"] == 2
        node._last_echo_wall -= 3.
        publish(15)
        assert node.source_counts["rtab_only"] == 3
    finally:
        node.close()
        rclpy.shutdown()
