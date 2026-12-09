#!/usr/bin/env python3
"""Stage 1 simulation-only equivalent near-body wake wrench."""
import argparse
import math
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
from stonefish_ros2.msg import ThrusterState

PUSH_ORIGIN_ARM_M = 0.10
PUSH_LIMIT_N = 40.0
PUSH_SUFFIXES = ("Fx_plus", "Fx_minus", "Fy_plus", "Fy_minus", "Fz_plus", "Fz_minus")


def thruster_geometry(robot_file):
    """Return body-frame lever arms and local +X axes in XML actuator order."""
    robot = ET.parse(robot_file).find(".//robot")
    if robot is None:
        raise ValueError(f"no robot in {robot_file}")
    geometry = []
    for actuator in robot.findall("./actuator"):
        if actuator.attrib.get("type") != "thruster":
            continue
        origin = actuator.find("origin")
        if origin is None:
            raise ValueError(f"missing origin for {actuator.attrib.get('name')}")
        arm = tuple(map(float, origin.attrib["xyz"].split()))
        _, pitch, yaw = map(float, origin.attrib["rpy"].split())
        if len(arm) != 3 or not all(math.isfinite(value) for value in (*arm, pitch, yaw)):
            raise ValueError("invalid thruster transform")
        # Rz(yaw) Ry(pitch) Rx(roll) applied to unit +X.
        axis = (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), -math.sin(pitch))
        geometry.append((arm, axis))
    if len(geometry) != 8:
        raise ValueError(f"expected 8 BlueROV2 thrusters, found {len(geometry)}")
    a = np.asarray(geometry, dtype=float)
    return a[:, 0, :], a[:, 1, :]


def target_wrench(thrust, arms, axes, forward_k, reverse_k):
    """Approximate additional opposing force per thruster, and r cross force."""
    k = np.where(thrust >= 0.0, forward_k, reverse_k)
    forces = -(k * thrust)[:, None] * axes
    return np.concatenate((forces.sum(axis=0), np.cross(arms, forces).sum(axis=0)))


def push_values(wrench):
    """Convert F/M about base-link origin to six native Push commands and clip."""
    fx, fy, fz, mx, my, mz = wrench
    da, db, dc = np.array([my, mz, mx]) / PUSH_ORIGIN_ARM_M
    raw = 0.5 * np.asarray([fx + da, fx - da, fy + db, fy - db, fz + dc, fz - dc])
    return np.clip(raw, -PUSH_LIMIT_N, PUSH_LIMIT_N)


def delivered_wrench(pushes):
    """Body-frame origin wrench implied by the clipped actuator command."""
    ax, bx, ay, by, az, bz = pushes
    return (ax + bx, ay + by, az + bz,
            PUSH_ORIGIN_ARM_M * (az - bz), PUSH_ORIGIN_ARM_M * (ax - bx),
            PUSH_ORIGIN_ARM_M * (ay - by))


class WakeNode(Node):
    def __init__(self, args):
        super().__init__("phase1_equivalent_wake")
        self.arms, self.axes = thruster_geometry(args.robot)
        self.enabled = args.enabled
        self.args = args
        self.random = np.random.default_rng(args.seed)
        self.filter = np.zeros(6)
        self.latest = None
        self.receipt = None
        self.tick = time.monotonic()
        self.pushes = [self.create_publisher(Float64, f"/stage1/wake/{name}", 1)
                       for name in PUSH_SUFFIXES]
        self.wrench = self.create_publisher(WrenchStamped, "/stage1/wake/wrench", 1)
        self.create_subscription(ThrusterState, args.thruster_topic, self.on_thrust, 1)
        self.create_service(SetBool, "/stage1/wake/enable", self.change_state)
        self.create_timer(0.05, self.emit)
        self.get_logger().info(f"simulation wake enabled={self.enabled} seed={args.seed}")

    def on_thrust(self, msg):
        thrust = np.asarray(msg.thrust, dtype=float)
        if thrust.shape == (8,) and np.all(np.isfinite(thrust)):
            self.latest = thrust
            self.receipt = time.monotonic()
        else:
            self.latest = self.receipt = None

    def change_state(self, request, response):
        self.enabled = request.data
        self.filter.fill(0.0)
        self.random = np.random.default_rng(self.args.seed)
        if not self.enabled:
            self.publish(np.zeros(6))
        response.success = True
        response.message = f"equivalent wake enabled={self.enabled}"
        return response

    def emit(self):
        now = time.monotonic()
        dt, self.tick = now - self.tick, now
        if not self.enabled or self.receipt is None or now - self.receipt > 0.25:
            self.filter.fill(0.0)
            self.publish(np.zeros(6))
            return
        desired = target_wrench(self.latest, self.arms, self.axes, self.args.k_plus, self.args.k_minus)
        self.filter += -math.expm1(-dt / self.args.tau) * (desired - self.filter)
        # Disable dimensional noise exactly with zero thrust; torques scale by rig arm length.
        sigma_f = self.args.noise * max(abs(self.latest))
        noise = self.random.normal(0, sigma_f, size=6)
        noise[3:] *= PUSH_ORIGIN_ARM_M
        self.publish(push_values(self.filter + noise))

    def publish(self, values):
        for pub, value in zip(self.pushes, values):
            pub.publish(Float64(data=float(value)))
        fx, fy, fz, mx, my, mz = map(float, delivered_wrench(values))
        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.args.frame
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = fx, fy, fz
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = mx, my, mz
        self.wrench.publish(msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", type=Path, required=True, help="rendered robot XML")
    parser.add_argument("--thruster-topic", default="/bluerov2/thrusters_state")
    parser.add_argument("--frame", default="bluerov2/base_link")
    parser.add_argument("--enabled", action="store_true", help="default off")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--k-plus", type=float, default=0.04)
    parser.add_argument("--k-minus", type=float, default=0.12)
    parser.add_argument("--tau", type=float, default=0.35, help="seconds")
    parser.add_argument("--noise", type=float, default=0.01, help="force fraction")
    args = parser.parse_args()
    if not all(math.isfinite(x) for x in (args.k_plus, args.k_minus, args.tau, args.noise)):
        parser.error("wake coefficients must be finite")
    if not (0 <= args.k_plus < args.k_minus and args.tau > 0 and args.noise >= 0 and args.seed >= 0):
        parser.error("require 0 <= k-plus < k-minus, tau > 0, noise >= 0 and seed >= 0")
    rclpy.init()
    node = WakeNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        # Humble may invalidate the context just before the executor's wait.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
