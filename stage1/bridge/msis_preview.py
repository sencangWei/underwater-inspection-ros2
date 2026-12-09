#!/usr/bin/env python3
"""Publish an optional CPU plan-position preview of the latest Stonefish MSIS image."""
import argparse
import math

import cv2
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def polar_echo_view(msg):
    """Stonefish stores angle in columns and far-to-near range in rows."""
    if msg.encoding not in ("8UC1", "mono8"):
        raise ValueError(f"unsupported MSIS image encoding {msg.encoding!r}, expected 8UC1")
    if not 1 < msg.width < 32767 or not 1 < msg.height < 32767:
        raise ValueError("invalid MSIS image dimensions")
    if msg.step < msg.width or len(msg.data) != msg.step * msg.height:
        raise ValueError("bad MSIS image stride or data length")
    return np.ndarray((msg.height, msg.width), dtype=np.uint8, buffer=msg.data, strides=(msg.step, 1))


def rgb_lookup(colormap):
    level = np.arange(256, dtype=np.float64) / 255.0
    if colormap == "hot":
        # Stonefish colorMapping.glsl, case Hot. No additional acoustic gain.
        rgb = np.stack((level / 0.4, (level - 0.4) / 0.4, (level - 0.8) / 0.2), axis=1)
    elif colormap == "gray":
        rgb = np.repeat(level[:, None], 3, axis=1)
    else:
        raise ValueError(f"unsupported colormap {colormap!r}")
    return np.rint(np.clip(rgb, 0, 1) * 255).astype(np.uint8)


class PPIRenderer:
    def __init__(self, size, range_min, range_max, colormap):
        if not 2 <= size <= 4096 or not (math.isfinite(range_max) and 0 <= range_min < range_max):
            raise ValueError("expected size in [2, 4096] and finite 0 <= range-min < range-max")
        axis = (np.arange(size, dtype=np.float32) + 0.5) * (2 / size) - 1
        x, y = np.meshgrid(axis, axis)
        radius = np.hypot(x, y)
        inner = range_min / range_max
        self.inside = (radius >= inner) & (radius <= 1)
        self.u = (np.arctan2(x, -y) + np.pi) / (2 * np.pi)
        self.v = (1 - radius) / (1 - inner)
        self.lookup = rgb_lookup(colormap)
        self.shape = None

    def render(self, polar):
        if self.shape != polar.shape:
            height, width = polar.shape
            # The original PPI reads the GL framebuffer bottom-first. In ROS image
            # coordinates its forward direction is up and increasing angle is right.
            # Wrap only angle. Clamping range here keeps BORDER_WRAP from sampling
            # the far bins at the inner ring or the near bins at the outside edge.
            x = self.u * width - 0.5
            y = np.clip(self.v * height - 0.5, 0, height - 1)
            self.maps = cv2.convertMaps(x, y, cv2.CV_16SC2)
            self.shape = polar.shape
        intensity = cv2.remap(polar, *self.maps, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        rgb = self.lookup[intensity]
        rgb[~self.inside] = 0
        return rgb


class MSISPreview(Node):
    def __init__(self, args):
        super().__init__("stage1_msis_preview")
        self.renderer = PPIRenderer(args.size, args.range_min, args.range_max, args.colormap)
        self.latest = None
        self.source_key = None
        self.publisher = self.create_publisher(Image, args.output_topic, 1)
        self.subscription = self.create_subscription(
            Image, args.input_topic, self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.timer = self.create_timer(1 / args.hz, self.emit, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"External MSIS display at up to {args.hz:g} Hz: {args.input_topic} -> {args.output_topic}")

    def on_image(self, msg):
        try:
            polar_echo_view(msg)
        except ValueError as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        key = (msg.header.frame_id, msg.header.stamp.sec, msg.header.stamp.nanosec)
        if self.source_key is not None and key[0] == self.source_key[0] and key[1:] <= self.source_key[1:]:
            return
        self.latest = msg
        self.source_key = key

    def emit(self):
        if self.latest is None:
            return
        raw = self.latest
        self.latest = None
        rgb = self.renderer.render(polar_echo_view(raw))
        msg = Image(header=raw.header, height=rgb.shape[0], width=rgb.shape[1],
                    encoding="rgb8", is_bigendian=0, step=rgb.shape[1] * 3, data=rgb.tobytes())
        self.publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-topic", default="/bluerov2/msis/image")
    parser.add_argument("--output-topic", default="/bluerov2/msis/display")
    parser.add_argument("--hz", type=float, default=5.0)
    parser.add_argument("--size", type=int, default=500)
    parser.add_argument("--range-min", type=float, default=0.75)
    parser.add_argument("--range-max", type=float, default=20.0)
    parser.add_argument("--colormap", choices=("hot", "gray"), default="hot")
    args = parser.parse_args()
    if not math.isfinite(args.hz) or not 0.1 <= args.hz <= 60:
        parser.error("--hz must be between 0.1 and 60")
    if not 2 <= args.size <= 4096 or not (math.isfinite(args.range_max) and 0 <= args.range_min < args.range_max):
        parser.error("expected size in [2, 4096] and finite 0 <= range-min < range-max")
    if args.input_topic == args.output_topic:
        parser.error("input and output topics must differ")
    # Do not let optional PPI rasterization occupy the CPU thread pool.
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    node = MSISPreview(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
