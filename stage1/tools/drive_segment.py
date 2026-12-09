#!/usr/bin/env python3
"""Repeat a short, truth-feedback reference segment and record tracking error."""
import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from stonefish_control_msgs.msg import TrajectoryPoint
from std_srvs.srv import Trigger
import yaml

from current_profile import update_period, velocity_at

CURRENT_TOPIC = "/stage1/current/velocity"


def reference(origin, elapsed, hold_pose):
    x, y, z = origin
    if hold_pose:
        return x, y, z, 0.0, "fixed_pose"
    if elapsed < 4.0:
        return x, y, z, 0.0, "settle"
    if elapsed < 16.0:
        return x + (elapsed - 4.0) * 0.18, y, z, 0.0, "straight"
    if elapsed < 21.0:
        return x + 2.16, y, z, (elapsed - 16.0) * 0.1, "turn"
    return x + 2.16, y, z, 0.5, "hold"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--duration", type=float, default=27)
    parser.add_argument("--hold-pose", action="store_true")
    args = parser.parse_args()
    config = yaml.safe_load(args.config.read_text())
    current = config["current"]
    period = update_period(current)
    rclpy.init()
    node = rclpy.create_node("stage1_truth_reference")
    pose = None
    pose_arrival = None

    def odometry(msg):
        nonlocal pose, pose_arrival
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        pose = (p.x, p.y, p.z, yaw)
        pose_arrival = time.monotonic()

    # Keep a single complete, most recent truth sample at the reference node.
    # This is not the production controller's subscription.
    node.create_subscription(Odometry, "/bluerov2/odometry", odometry,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    command = node.create_publisher(TrajectoryPoint, "/bluerov2/cmd_pose", 10)
    flow = node.create_publisher(Vector3, CURRENT_TOPIC, 10)
    enable = node.create_client(Trigger, "/stage1_sim/enable_currents")
    try:
        deadline = time.monotonic() + 20
        while (pose is None or command.get_subscription_count() == 0 or flow.get_subscription_count() == 0
               or not enable.service_is_ready()):
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError("controller, truth odometry, current subscriber or enable service unavailable")
            executor.spin_once(timeout_sec=0.1)
        # 1.6 Ocean::velocityFieldsEnabled_ is false by default, even with a parsed Uniform field.
        future = enable.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=5)
        if not future.done() or not future.result().success:
            raise RuntimeError("Ocean current enable was not acknowledged")
        node.get_logger().info(f"CURRENT_ENABLE_ACK: {future.result().message}")
        start = time.monotonic()
        tick = start
        with args.output.open("w", newline="", buffering=1) as handle:
            writer = csv.writer(handle)
            writer.writerow(["wall_s","elapsed_s","segment","x_ref","y_ref","z_ref","yaw_ref",
                             "x_truth","y_truth","z_truth","yaw_truth","current_x","current_y","current_z"])
            while rclpy.ok() and time.monotonic() - start < args.duration:
                now = time.monotonic()
                if now < tick:
                    executor.spin_once(timeout_sec=min(0.02, tick-now))
                    continue
                # Service a waiting depth-one sample after scheduling delays
                # before judging source freshness.
                executor.spin_once(timeout_sec=0)
                now = time.monotonic()
                if now - pose_arrival > 0.5:
                    raise RuntimeError("truth odometry timed out")
                tick = now + period
                elapsed = now - start
                x, y, z, yaw, segment = reference(config["spawn_ned_m"], elapsed, args.hold_pose)
                target = TrajectoryPoint()
                target.header.stamp = node.get_clock().now().to_msg()
                target.header.frame_id = "world_ned"
                target.pose.position.x, target.pose.position.y, target.pose.position.z = x, y, z
                target.pose.orientation.z, target.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                command.publish(target)
                cx, cy, cz = velocity_at(current, elapsed)
                flow.publish(Vector3(x=cx, y=cy, z=cz))
                writer.writerow([time.time(),elapsed,segment,x,y,z,yaw,*pose,cx,cy,cz])
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
