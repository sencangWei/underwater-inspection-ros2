#!/usr/bin/env python3
"""Isolated ROS 2 moving-start experiment, using source-clock sensor observations only."""

import argparse
from collections import deque
import json
from pathlib import Path
import signal
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String


PHASE2 = Path(__file__).resolve().parents[1] / "evidence/phase2"
sys.path[:0] = [str(PHASE2 / "static-stereo-bootstrap-20261208/geometric"),
               str(PHASE2 / "svin2-dynamic-start-20261208")]
from track import PREFIX, Tracker, camera_model, cv, decode_image
from start_probe import BIAS_PATH, NS, metric, solve_visual

CAMERAS = tuple(PREFIX + s + "/image_color" for s in ("left", "right"))
INFOS = tuple(PREFIX + s + "/camera_info" for s in ("left", "right"))
IMU = "/bluerov2/imu"
ACOUSTIC = "/stage2_acoustic/relative_xy"
OUT = "/stage2_startup/dynamic_seed"
MAX_SEED_AGE_NS = NS  # Matches the native admission guard, including IMU propagation.
HISTORY_NS = 8 * NS     # Retain stereo history until the delayed scan result arrives.


class Startup(Node):
    def __init__(self, config, boot, log):
        super().__init__("stage2_dynamic_startup")
        self.config, self.boot, self.log = config, boot, log
        self.clock, self.sent = 0, False
        self.count = dict(imu=0, stereo=0, acoustic=0)
        self.images = [{}, {}]
        self.infos = [None, None]
        self.tracker = None
        self.frames, self.imu, self.acoustic = deque(maxlen=128), deque(maxlen=1024), deque(maxlen=16)
        self.last_attempt = self.last_status = None
        self.bias = json.loads(BIAS_PATH.read_text())
        cv.setNumThreads(2)
        cv.setRNGSeed(192)
        self.pub = self.create_publisher(String, OUT, 4)
        qos = QoSProfile(depth=128, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self.on_clock, qos)
        self.create_subscription(Imu, IMU, self.on_imu, qos)
        self.create_subscription(String, ACOUSTIC, self.on_acoustic, 32)
        for i, (camera, info) in enumerate(zip(CAMERAS, INFOS, strict=True)):
            self.create_subscription(Image, camera, lambda msg, side=i: self.on_image(side, msg),
                                     QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(CameraInfo, info, lambda msg, side=i: self.on_info(side, msg), qos)
        self.create_timer(.01, self.try_seed)
        self.report("configured", boot_ns=boot, bias=self.bias, inputs=["/clock", IMU, *CAMERAS, *INFOS, ACOUSTIC])

    def report(self, event, **rest):
        self.log.write(json.dumps(dict(event=event, clock_ns=self.clock, **rest), allow_nan=False) + "\n")

    def on_clock(self, msg):
        stamp = metric.ns(msg.clock)
        if stamp < self.clock:
            # A new ROS clock epoch cannot use observations from this one.
            raise RuntimeError("regressed source clock during isolated replay")
        self.clock = stamp

    def on_info(self, side, msg):
        signature = lambda info: (info.width, info.height, tuple(info.k), tuple(info.d), info.header.frame_id)
        previous = self.infos[side]
        if previous is not None:
            if signature(previous) != signature(msg):
                raise RuntimeError("stereo calibration changed during replay")
            return
        self.infos[side] = msg
        if all(x is not None for x in self.infos):
            self.tracker = Tracker(camera_model(self.config, self.infos))
            self.report("calibrated", baseline_m=self.tracker.baseline)

    def on_imu(self, msg):
        st = metric.ns(msg.header.stamp)
        if self.sent or st < self.boot or (self.imu and st <= self.imu[-1][0]):
            return
        if msg.header.frame_id != "bluerov2/imu":
            raise RuntimeError("unexpected IMU frame for the known simulation body alignment")
        self.imu.append((st, metric.xyz(msg.angular_velocity), metric.xyz(msg.linear_acceleration)))
        self.count["imu"] += 1

    def on_image(self, side, msg):
        st = metric.ns(msg.header.stamp)
        if self.sent or self.tracker is None or st < self.boot or (self.frames and st <= self.frames[-1]["stamp_ns"]):
            return
        info = self.infos[side]
        if (msg.width, msg.height, msg.header.frame_id) != (info.width, info.height, info.header.frame_id):
            raise RuntimeError("image does not match the admitted calibration")
        other = self.images[1-side].pop(st, None)
        if other is None:
            self.images[side][st] = msg
            if len(self.images[side]) > 8:
                del self.images[side][min(self.images[side])]
            return
        images = (msg, other) if side == 0 else (other, msg)
        left, right = [decode_image(im)[1] for im in images]
        row = self.tracker.update(st, left, right)
        self.frames.append(row)
        self.count["stereo"] += 1

    def on_acoustic(self, msg):
        if self.sent:
            return
        try:
            a, b, available, first, last, dx, dy = msg.data.split()
            a, b, available, first, last = map(int, (a, b, available, first, last))
            dx, dy = float(dx), float(dy)
            if not (self.boot <= first <= a < b <= last <= available and
                    np.all(np.isfinite([dx, dy])) and self.clock > 0 and
                    available <= self.clock + 200_000_000 and
                    (not self.acoustic or first > self.acoustic[-1]["support_last_ns"])):
                raise ValueError("invalid or pre-boot acoustic support")
        except ValueError as exc:
            self.report("acoustic_rejected", reason=str(exc))
            return
        self.count["acoustic"] += 1
        self.acoustic.append(dict(reference_ns=a, moving_ns=b, support_first_ns=first, support_last_ns=last,
                                  acoustic_available_ns=available, acoustic_receipt_ns=self.clock,
                                  decision_clock_ns=max(self.clock, available),
                                  T_reference_moving=dict(x_m=dx, y_m=dy)))
        self.report("acoustic_received", **self.acoustic[-1])

    def try_seed(self):
        if self.sent or self.clock < self.boot:
            return
        floor = max(self.boot, self.clock-HISTORY_NS)
        pairs = [p for p in self.acoustic if p["support_first_ns"] >= floor and p["decision_clock_ns"] <= self.clock]
        if not pairs or not self.imu or not self.frames:
            return
        attempt = (self.frames[-1]["stamp_ns"], len(self.acoustic))
        if attempt == self.last_attempt:
            return
        # Wait for the latest source frame and its right-hand raw IMU bracket before fitting.
        if attempt[0] > min(self.clock, self.imu[-1][0]):
            return
        self.last_attempt = attempt
        imu = [row for row in self.imu if floor <= row[0] <= self.clock]
        if len(imu) < 2:
            return
        stamps, gyro, accel = [np.asarray(v) for v in zip(*imu)]
        result = solve_visual(self.frames, pairs, (stamps, gyro, accel), floor, self.clock, self.bias)
        seed = result.get("seed")
        reason = result["reason"]
        if seed and self.clock - seed["stamp_ns"] > MAX_SEED_AGE_NS:
            reason = "accepted_geometry_but_seed_is_stale"
            seed = None
        if not seed:
            if reason != self.last_status:
                self.report("withheld", reason=reason, result=result)
                self.last_status = reason
            return
        packet = " ".join(str(x) for x in (seed["stamp_ns"], result["available_ns"], self.clock,
                                            *seed["velocity_body_mps"], *seed["gravity_body_mps2"]))
        self.pub.publish(String(data=packet))
        self.sent = True
        self.report("published", wire=packet, result=result)

    def close(self):
        self.report("shutdown", counts=self.count, sent=self.sent,
                    reason=None if self.sent else ("no_independent_post_boot_acoustic_pair" if
                                                  not self.count["acoustic"] else self.last_status))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--boot-ns", type=int, required=True)
    args = parser.parse_args()
    if args.boot_ns <= 0:
        parser.error("cold-start epoch must be a positive source timestamp")
    rclpy.init(args=[])
    stop = False

    def halt(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, halt)
    signal.signal(signal.SIGTERM, halt)
    with args.trace.open("x", buffering=1) as trace:
        node = Startup(args.config, args.boot_ns, trace)
        try:
            while not stop and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.04)
        finally:
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
