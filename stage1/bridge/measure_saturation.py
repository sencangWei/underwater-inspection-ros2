#!/usr/bin/env python3
"""Measure steady horizontal thrust in a fixed, still-water Stage 1 fixture."""
import csv
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from stonefish_ros2.msg import ThrusterState

from wake_node import thruster_geometry


def main():
    evidence = Path(sys.argv[1])
    _, axes = thruster_geometry(evidence / "config/robot.scn")
    if np.any(np.abs(np.abs(axes[:4, 0]) - math.sqrt(0.5)) > 1e-6):
        raise ValueError("expected horizontal thrusters mounted at 45 degrees")
    stats = {}
    rows = []
    window_start = math.inf
    direction = ""
    max_body_speed = 0.0
    got_odom = False
    latest = None
    rclpy.init()
    node = Node("stage1_thrust_saturation")
    pwm = node.create_publisher(Float64MultiArray, "/bluerov2/setpoint/pwm", 1)

    def observe(msg):
        nonlocal latest
        latest = msg
        now = time.monotonic()
        if now >= window_start:
            rows.append((direction, now - window_start, *msg.thrust[:4], *msg.rpm[:4]))

    def observe_odom(msg):
        nonlocal got_odom, max_body_speed
        got_odom = True
        linear = msg.twist.twist.linear
        max_body_speed = max(max_body_speed, math.hypot(linear.x, linear.y, linear.z))

    node.create_subscription(ThrusterState, "/bluerov2/thrusters_state", observe, 1)
    node.create_subscription(Odometry, "/bluerov2/odometry", observe_odom, 1)
    try:
        deadline = time.monotonic() + 10.0
        while (latest is None or not got_odom or not pwm.get_subscription_count()) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if latest is None or not got_odom or not pwm.get_subscription_count():
            raise RuntimeError("missing PWM, thrust or odometry topics")
        for direction, command in (("forward", 1.0), ("reverse", -1.0)):
            rows_before = len(rows)
            end = time.monotonic() + 5.0
            window_start = end - 1.0
            msg = Float64MultiArray(data=[command] * 4 + [0.0] * 4)
            send_time = 0.0
            while time.monotonic() < end:
                now = time.monotonic()
                if now >= send_time:
                    pwm.publish(msg)
                    send_time = now + 0.02
                rclpy.spin_once(node, timeout_sec=0.005)
            window_start = math.inf
            measurements = np.asarray([row[2:] for row in rows[rows_before:]], dtype=float)
            if len(measurements) < 10 or not np.all(np.isfinite(measurements)):
                raise RuntimeError(f"too few valid samples for {direction}: {len(measurements)}")
            thrust = measurements[:, :4]
            signed_surge = thrust @ axes[:4, 0]
            absolute_sum = math.sqrt(0.5) * np.abs(thrust).sum(axis=1)
            surge_median = float(np.median(signed_surge))
            if surge_median * command <= 0 or np.ptp(signed_surge) > 0.01 * abs(surge_median):
                raise RuntimeError(f"{direction} surge had the wrong sign or did not settle")
            stats[direction] = dict(
                normalized_pwm=list(msg.data), samples=len(thrust),
                signed_axial_force_median_n=np.median(thrust, axis=0).tolist(),
                rpm_median=np.median(measurements[:, 4:], axis=0).tolist(),
                body_surge_median_n=surge_median,
                body_surge_range_n=[float(signed_surge.min()), float(signed_surge.max())],
                abs_thrust_projected_median_n=float(np.median(absolute_sum)),
            )
        pwm.publish(Float64MultiArray(data=[0.0] * 8))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if max_body_speed > 1e-4:
        raise RuntimeError(f"fixture moved despite fixed=true: {max_body_speed} m/s")
    summary = dict(
        case="B0", fixed=True, current_ned_mps=[0.0] * 3, wake_enabled=False,
        max_odom_body_speed_mps=max_body_speed, sample_window_s=1.0,
        reverse_to_forward_force_ratio=abs(stats["reverse"]["body_surge_median_n"] / stats["forward"]["body_surge_median_n"]),
        **stats,
    )
    with (evidence / "samples.csv").open("w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["direction", "window_elapsed_s", "FR_N", "FL_N", "BR_N", "BL_N",
                         "FR_rpm", "FL_rpm", "BR_rpm", "BL_rpm"])
        writer.writerows(rows)
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
