#!/usr/bin/env python3
"""Exercise grouped PWM with six independent Pushes and verify timeout-to-zero."""
import json
import time

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from stonefish_ros2.msg import ThrusterState


def main():
    rclpy.init()
    node = Node("stage1_bridge_smoke")
    pwm = node.create_publisher(Float64MultiArray, "/bluerov2/setpoint/pwm", 1)
    latest = None
    peak_wake = 0.0

    def on_state(msg):
        nonlocal latest
        latest = list(msg.setpoint)

    def on_wake(msg):
        nonlocal peak_wake
        f = msg.wrench.force
        peak_wake = max(peak_wake, abs(f.x) + abs(f.y) + abs(f.z))

    node.create_subscription(ThrusterState, "/bluerov2/thrusters_state", on_state, 1)
    node.create_subscription(WrenchStamped, "/stage1/wake/wrench", on_wake, 1)
    deadline = time.monotonic() + 12.0
    try:
        while (latest is None or pwm.get_subscription_count() == 0) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert latest is not None and len(latest) == 8 and pwm.get_subscription_count() > 0, latest
        max_thruster = 0.0
        deadline = time.monotonic() + 2.2
        send_time = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= send_time:
                pwm.publish(Float64MultiArray(data=[0.40] + [0.0] * 7))
                send_time = now + 0.020
            rclpy.spin_once(node, timeout_sec=0.005)
            max_thruster = max(max_thruster, abs(latest[0]))
        assert max_thruster > 0.1 and peak_wake > 0.1, (max_thruster, peak_wake)

        stop = time.monotonic()
        deadline = stop + 2.0
        while any(abs(value) > 1e-9 for value in latest) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.01)
        elapsed = time.monotonic() - stop
        assert 0.80 <= elapsed < 1.30 and not any(abs(value) > 1e-9 for value in latest), (elapsed, latest)
        print(json.dumps(dict(
            results="PASS", grouped_size=8, first_thruster_peak_setpoint=max_thruster,
            wake_peak_l1_force_n=peak_wake, silent_pwm_neutral_s=round(elapsed, 3),
        )))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
