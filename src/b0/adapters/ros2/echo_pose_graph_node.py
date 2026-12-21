"""ROS 2 adapter for the online Echo keyframe pose graph.

Subscribes to the canonical ``b0_msgs/SonarScan`` Echo topic and admitted
provisional odometry, runs the causal ``EchoPoseGraphOnline`` core tracker,
and publishes its ``stage3_map -> stage3_odom`` correction as a
``tf2_msgs/TFMessage`` on ``/stage3/echo_pose_graph/map_to_odom``.  The
unified map TF node fuses this with RTAB-Map's correction and publishes the
single canonical ``stage3_map`` transform on ``/stage3/live_tf``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from bisect import bisect_left
from collections import deque
from dataclasses import asdict
from pathlib import Path

import numpy as np

_SRC = Path(__file__).resolve().parents[3]
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.adapters.ros2.scan_codec import from_ros_message
from b0.localization.echo_pose_graph import (
    EchoMapCorrection,
    EchoPoseGraphConfig,
    EchoPoseGraphOnline,
    correction_within_gate,
    echo_scan_to_xy_points,
    wrap_angle,
)

DEFAULT_SCAN_TOPIC = "/b0/sensors/sonar/echo/scan"
DEFAULT_ODOM_TOPIC = "/stage3/provisional/odometry"
DEFAULT_TF_TOPIC = "/stage3/echo_pose_graph/map_to_odom"
MAP_FRAME = "stage3_map"
ODOM_FRAME = "stage3_odom"
MAX_ODOM_GAP_NS = 220_000_000


def _percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * p / 100.0
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _odom_source_ns(header) -> int:
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def _odom_pose_se2(msg) -> np.ndarray | None:
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
        return None
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if abs(norm - 1.0) > 1e-3:
        return None
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
    return np.array([float(p.x), float(p.y), float(yaw)], dtype=float)


class EchoPoseGraphNode:
    """Online Echo pose-graph adapter publishing a map->odom correction."""

    def __init__(
        self,
        *,
        node_name: str = "b0_echo_pose_graph",
        scan_topic: str = DEFAULT_SCAN_TOPIC,
        odom_topic: str = DEFAULT_ODOM_TOPIC,
        tf_topic: str = DEFAULT_TF_TOPIC,
        config: EchoPoseGraphConfig | None = None,
        trace_path: Path | None = None,
        summary_path: Path | None = None,
    ) -> None:
        import rclpy
        from b0_msgs.msg import SonarScan as RosSonarScan
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from tf2_msgs.msg import TFMessage

        self._rclpy = rclpy
        self.config = EchoPoseGraphConfig() if config is None else config
        self.tracker = EchoPoseGraphOnline(self.config)
        self.scan_topic = scan_topic
        self.odom_topic = odom_topic
        self.tf_topic = tf_topic
        self.scan_count = 0
        self.decode_errors = 0
        self.first_error: str | None = None
        self.timestamp_regressions = 0
        self.missing_pose = 0
        self.pending_scans_dropped = 0
        self.low_point_scans = 0
        self.odom_samples = 0
        self.odom_errors = 0
        self.correction_publishes = 0
        self.gate_rejections = 0
        self._first_stamp_ns: int | None = None
        self._last_stamp_ns: int | None = None
        self._odom_stamps: list[int] = []
        self._odom_poses: list[np.ndarray] = []
        self._pending_scans: deque[tuple[object, int]] = deque(maxlen=50)
        self._latest_safe_correction = np.zeros(3, dtype=float)
        self._has_safe_correction = False
        self._step_ms: list[float] = []
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")

        self.node = Node(node_name)
        self._odom_subscription = self.node.create_subscription(
            Odometry, self.odom_topic, self._on_odom, qos_profile_sensor_data)
        self._scan_subscription = self.node.create_subscription(
            RosSonarScan, self.scan_topic, self._on_scan, 10)
        self._tf_publisher = self.node.create_publisher(TFMessage, self.tf_topic, 10)
        self._tf_message_type = TFMessage

    def _on_odom(self, msg) -> None:
        tick = _odom_source_ns(msg.header)
        if msg.header.frame_id != ODOM_FRAME:
            self.odom_errors += 1
            return
        pose = _odom_pose_se2(msg)
        if tick <= 0 or pose is None:
            self.odom_errors += 1
            return
        if self._odom_stamps and tick <= self._odom_stamps[-1]:
            if tick < self._odom_stamps[-1]:
                self.timestamp_regressions += 1
            return
        self._odom_stamps.append(tick)
        self._odom_poses.append(pose)
        self.odom_samples += 1
        if len(self._odom_stamps) > 4000:
            self._odom_stamps = self._odom_stamps[-3000:]
            self._odom_poses = self._odom_poses[-3000:]
        self._drain_pending_scans()

    def _odom_at(self, tick: int) -> np.ndarray | None:
        if not self._odom_stamps:
            return None
        index = bisect_left(self._odom_stamps, tick)
        if index < len(self._odom_stamps) and self._odom_stamps[index] == tick:
            return self._odom_poses[index].copy()
        if index == 0 or index == len(self._odom_stamps):
            return None
        lo, hi = self._odom_stamps[index - 1], self._odom_stamps[index]
        if hi - lo > MAX_ODOM_GAP_NS:
            return None
        p0, p1 = self._odom_poses[index - 1], self._odom_poses[index]
        fraction = (tick - lo) / float(hi - lo)
        x = float(p0[0]) + fraction * float(p1[0] - p0[0])
        y = float(p0[1]) + fraction * float(p1[1] - p0[1])
        yaw = wrap_angle(
            float(p0[2]) + fraction * wrap_angle(float(p1[2] - p0[2])))
        return np.array([x, y, yaw], dtype=float)

    def _publish_correction(self, stamp_ns: int, correction: np.ndarray) -> None:
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import TransformStamped

        msg = self._tf_message_type()
        transform = TransformStamped()
        transform.header.stamp = Time(
            sec=int(stamp_ns // 1_000_000_000),
            nanosec=int(stamp_ns % 1_000_000_000),
        )
        transform.header.frame_id = MAP_FRAME
        transform.child_frame_id = ODOM_FRAME
        transform.transform.translation.x = float(correction[0])
        transform.transform.translation.y = float(correction[1])
        transform.transform.translation.z = 0.0
        yaw = float(wrap_angle(correction[2]))
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(yaw * 0.5)
        transform.transform.rotation.w = math.cos(yaw * 0.5)
        msg.transforms = [transform]
        self._tf_publisher.publish(msg)
        self.correction_publishes += 1

    def _on_scan(self, msg) -> None:
        receive_ns = time.monotonic_ns()
        try:
            scan = from_ros_message(msg)
        except Exception as exc:
            self.decode_errors += 1
            if self.first_error is None:
                self.first_error = f"{type(exc).__name__}: {exc}"
            return
        if self._first_stamp_ns is None:
            self._first_stamp_ns = scan.stamp_ns
        if self._last_stamp_ns is not None and scan.stamp_ns <= self._last_stamp_ns:
            self.timestamp_regressions += 1
            return
        self._last_stamp_ns = scan.stamp_ns
        self.scan_count += 1
        if self._odom_stamps and scan.stamp_ns <= self._odom_stamps[-1]:
            self._process_scan(scan, receive_ns)
        else:
            if len(self._pending_scans) == self._pending_scans.maxlen:
                self.pending_scans_dropped += 1
            self._pending_scans.append((scan, receive_ns))

    def _drain_pending_scans(self) -> None:
        while self._pending_scans:
            scan, receive_ns = self._pending_scans[0]
            if not self._odom_stamps or scan.stamp_ns > self._odom_stamps[-1]:
                break
            self._pending_scans.popleft()
            self._process_scan(scan, receive_ns)

    def _process_scan(self, scan, receive_ns: int) -> None:
        pose = self._odom_at(scan.stamp_ns)
        if pose is None:
            self.missing_pose += 1
            return
        points = echo_scan_to_xy_points(scan, self.config)
        if len(points) < self.config.min_sample_points:
            self.low_point_scans += 1
        started = time.perf_counter()
        update = self.tracker.add_scan(scan.stamp_ns, pose, points)
        step_ms = (time.perf_counter() - started) * 1000.0
        self._step_ms.append(step_ms)
        if update.keyframe_index is None or update.correction is None:
            return

        correction_meta: EchoMapCorrection = update.correction
        correction = np.asarray(correction_meta.pose, dtype=float)
        gate_ok = correction_within_gate(correction, self.config)
        if gate_ok:
            self._latest_safe_correction = correction.copy()
            self._has_safe_correction = True
        else:
            self.gate_rejections += 1
        published = False
        if self._has_safe_correction:
            self._publish_correction(scan.stamp_ns, self._latest_safe_correction)
            published = True
        if self._trace_file is not None:
            line = {
                "stamp_ns": scan.stamp_ns,
                "keyframe_stamp_ns": correction_meta.stamp_ns,
                "keyframe_index": correction_meta.keyframe_index,
                "loops": correction_meta.loop_count,
                "updated": correction_meta.updated,
                "gate_ok": gate_ok,
                "published": published,
                "x_m": float(self._latest_safe_correction[0]),
                "y_m": float(self._latest_safe_correction[1]),
                "yaw_rad": float(self._latest_safe_correction[2]),
                "step_ms": step_ms,
                "receive_monotonic_ns": receive_ns,
            }
            self._trace_file.write(json.dumps(line, sort_keys=True) + "\n")
            self._trace_file.flush()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> dict:
        tail = self.tracker.flush()
        self.node.destroy_subscription(self._odom_subscription)
        self.node.destroy_subscription(self._scan_subscription)
        self.node.destroy_publisher(self._tf_publisher)
        self.node.destroy_node()
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None
        summary = {
            "scan_topic": self.scan_topic,
            "odom_topic": self.odom_topic,
            "tf_topic": self.tf_topic,
            "config": asdict(self.config),
            "scans": self.scan_count,
            "odom_samples": self.odom_samples,
            "odom_errors": self.odom_errors,
            "decode_errors": self.decode_errors,
            "first_error": self.first_error,
            "missing_pose": self.missing_pose,
            "pending_scans_dropped": self.pending_scans_dropped,
            "pending_scans_remaining": len(self._pending_scans),
            "low_point_scans": self.low_point_scans,
            "timestamp_regressions": self.timestamp_regressions,
            "keyframes": len(self.tracker.keyframes),
            "candidate_pairs": self.tracker.candidate_pairs,
            "accepted_pairs": self.tracker.accepted_pairs,
            "selected_closures": len(self.tracker.closures),
            "optimizations": self.tracker.optimizations,
            "correction_publishes": self.correction_publishes,
            "gate_rejections": self.gate_rejections,
            "tail_flush_keyframe": None if tail is None else tail.keyframe_index,
            "step_ms_p50": _percentile(self._step_ms, 50.0),
            "step_ms_p95": _percentile(self._step_ms, 95.0),
            "step_ms_max": max(self._step_ms) if self._step_ms else None,
            "first_stamp_ns": self._first_stamp_ns,
            "last_stamp_ns": self._last_stamp_ns,
            "latest_correction_pose": [
                float(v) for v in self._latest_safe_correction],
        }
        if self._summary_path is not None:
            self._summary_path.parent.mkdir(parents=True, exist_ok=True)
            self._summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan-topic", default=DEFAULT_SCAN_TOPIC)
    parser.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC)
    parser.add_argument("--tf-topic", default=DEFAULT_TF_TOPIC)
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    node = EchoPoseGraphNode(
        scan_topic=args.scan_topic,
        odom_topic=args.odom_topic,
        tf_topic=args.tf_topic,
        trace_path=args.trace,
        summary_path=args.summary,
    )
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    finally:
        summary = node.close()
        print(json.dumps(summary, sort_keys=True), flush=True)
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
