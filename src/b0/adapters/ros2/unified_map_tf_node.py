"""Publish one canonical ``stage3_map -> stage3_odom`` TF from RTAB and Echo.

Both RTAB-Map (``/stage3/rtab_tf``) and the Echo pose graph
(``/stage3/echo_pose_graph/map_to_odom``) estimate a map->odom correction in
the same initial odometry gauge.  This node fuses them into one transform on
``/stage3/live_tf`` so mapping, Nav2, planning and pilot feedback all consume
the same canonical ``stage3_map`` frame.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

_SRC = Path(__file__).resolve().parents[3]
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.localization.echo_pose_graph import wrap_angle
from b0.localization.map_frame_fusion import MapFusionConfig, fuse_map_to_odom

DEFAULT_RTAB_TF_TOPIC = "/stage3/rtab_tf"
DEFAULT_ECHO_TF_TOPIC = "/stage3/echo_pose_graph/map_to_odom"
DEFAULT_OUT_TF_TOPIC = "/stage3/live_tf"
MAP_FRAME = "stage3_map"
ODOM_FRAME = "stage3_odom"


def _quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _parse_transform(tf, parent: str, child: str):
    if (tf.header.frame_id, tf.child_frame_id) != (parent, child):
        return None
    t = tf.transform.translation
    q = tf.transform.rotation
    quat = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = float(np.linalg.norm(quat))
    values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
    if (not all(math.isfinite(float(v)) for v in values)
            or abs(norm - 1.0) > 1e-3):
        return None
    stamp_ns = int(tf.header.stamp.sec) * 1_000_000_000 + int(tf.header.stamp.nanosec)
    pose_se2 = np.array([float(t.x), float(t.y), _quat_yaw(q.x, q.y, q.z, q.w)])
    return (
        stamp_ns,
        np.array([float(t.x), float(t.y), float(t.z)]),
        quat / norm,
        pose_se2,
    )


class UnifiedMapTfNode:
    """Fuse RTAB-Map and Echo map->odom corrections into ``stage3_map``."""

    def __init__(
        self,
        *,
        node_name: str = "b0_unified_map_tf",
        rtab_tf_topic: str = DEFAULT_RTAB_TF_TOPIC,
        echo_tf_topic: str = DEFAULT_ECHO_TF_TOPIC,
        out_tf_topic: str = DEFAULT_OUT_TF_TOPIC,
        config: MapFusionConfig | None = None,
        max_echo_age_s: float = 1.5,
        max_echo_update_age_s: float | None = None,
        trace_path: Path | None = None,
        summary_path: Path | None = None,
    ) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from tf2_msgs.msg import TFMessage
        from std_msgs.msg import Int64

        self._rclpy = rclpy
        self.config = MapFusionConfig() if config is None else config
        self.max_echo_age_s = float(max_echo_age_s)
        if max_echo_update_age_s is not None and max_echo_update_age_s <= 0.0:
            raise ValueError("max_echo_update_age_s must be positive")
        self.max_echo_update_age_s = (
            None if max_echo_update_age_s is None else float(max_echo_update_age_s))
        self.rtab_tf_topic = rtab_tf_topic
        self.echo_tf_topic = echo_tf_topic
        self.out_tf_topic = out_tf_topic
        self._tf_message_type = TFMessage

        self.rtab_messages = 0
        self.echo_messages = 0
        self.published = 0
        self.source_counts: dict[str, int] = {}
        self.stale_echo_publishes = 0
        self.stale_echo_update_publishes = 0
        self.source_gate_rejections = 0
        self.rtab_step_rejections = 0
        self.max_discrepancy_translation_m = 0.0
        self.max_discrepancy_rotation_rad = 0.0
        self.first_stamp_ns: int | None = None
        self.last_stamp_ns: int | None = None
        self.echo_first_correction_stamp_ns: int | None = None
        self._last_rtab: tuple[int, np.ndarray, np.ndarray, np.ndarray] | None = None
        self._rtab_reject_streak = 0
        self._rtab_gate_streak = 0
        self._rtab_gate_candidate: np.ndarray | None = None
        self._relaxed_rtab_config = replace(
            self.config,
            max_source_translation_m=max(self.config.max_source_translation_m, 2.0),
            max_source_rotation_rad=max(self.config.max_source_rotation_rad, 0.15))
        self._last_echo_pose: np.ndarray | None = None
        self._last_echo_stamp_ns: int | None = None
        self._relocalized_stamp_ns: int | None = None
        self._last_echo_wall: float | None = None
        self._last_echo_update_wall: float | None = None
        self._echo_has_correction = False
        self._last_fused_pose: np.ndarray | None = None
        self._last_output_transform: np.ndarray | None = None
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")

        self.node = Node(node_name)
        self._rtab_subscription = self.node.create_subscription(
            TFMessage, self.rtab_tf_topic, self._on_rtab, qos_profile_sensor_data)
        self._echo_subscription = self.node.create_subscription(
            TFMessage, self.echo_tf_topic, self._on_echo, qos_profile_sensor_data)
        self._reloc_subscription = self.node.create_subscription(
            Int64, self.echo_tf_topic + "/relocalized_stamp", self._on_relocalization, 10)
        self._publisher = self.node.create_publisher(TFMessage, self.out_tf_topic, 100)

    def _on_rtab(self, msg) -> None:
        for tf in msg.transforms:
            parsed = _parse_transform(tf, MAP_FRAME, ODOM_FRAME)
            if parsed is None:
                continue
            self.rtab_messages += 1
            if self._last_rtab is not None:
                previous = self._last_rtab[3]
                current = parsed[3]
                step_translation = float(np.linalg.norm(current[:2] - previous[:2]))
                step_rotation = float(abs(wrap_angle(float(current[2] - previous[2]))))
                if (step_translation > self.config.max_source_step_translation_m
                        or step_rotation > self.config.max_source_step_rotation_rad):
                    self._rtab_reject_streak += 1
                    if self._rtab_reject_streak < 3:
                        self.rtab_step_rejections += 1
                        self._publish(stamp_override_ns=parsed[0])
                        return
                # Accept a persistent loop-closure jump after 3 consecutive
                # updates; a single-frame spike is still rejected above.
            self._rtab_reject_streak = 0
            self._last_rtab = parsed
            self._publish()
            return

    def _on_relocalization(self, msg) -> None:
        # Missing, delayed or unrelated evidence must not authorize a new TF.
        self._relocalized_stamp_ns = msg.data

    def _on_echo(self, msg) -> None:
        for tf in msg.transforms:
            parsed = _parse_transform(tf, MAP_FRAME, ODOM_FRAME)
            if parsed is None:
                continue
            stamp_ns, _, _, pose = parsed
            now_wall = time.monotonic()
            previous_pose = self._last_echo_pose
            changed = bool(
                previous_pose is None
                or np.linalg.norm(pose[:2] - previous_pose[:2]) > 1e-6
                or abs(wrap_angle(float(pose[2] - previous_pose[2]))) > 1e-6)
            self._last_echo_pose = pose
            self._last_echo_stamp_ns = stamp_ns
            self._last_echo_wall = now_wall
            self.echo_messages += 1
            if not self._echo_has_correction and (
                    np.linalg.norm(pose[:2]) > 1e-6
                    or abs(pose[2]) > 1e-6):
                self._echo_has_correction = True
                self.echo_first_correction_stamp_ns = stamp_ns
            if self._echo_has_correction and changed:
                self._last_echo_update_wall = now_wall
            return

    def _publish(self, stamp_override_ns: int | None = None) -> None:
        if self._last_rtab is None:
            return
        rtab_stamp_ns, rtab_translation, rtab_quat, rtab_pose = self._last_rtab
        output_stamp_ns = rtab_stamp_ns if stamp_override_ns is None else int(stamp_override_ns)
        now = time.monotonic()
        echo_pose = None
        echo_stale = False
        echo_update_stale = False
        if (self._echo_has_correction and self._last_echo_pose is not None
                and self._last_echo_wall is not None):
            if now - self._last_echo_wall <= self.max_echo_age_s:
                echo_pose = self._last_echo_pose
            else:
                echo_stale = True
                self.stale_echo_publishes += 1
        if echo_pose is not None and self.max_echo_update_age_s is not None:
            if (self._last_echo_update_wall is None
                    or now - self._last_echo_update_wall > self.max_echo_update_age_s):
                echo_pose = None
                echo_update_stale = True
                self.stale_echo_update_publishes += 1
        verified = (echo_pose is not None and self._relocalized_stamp_ns is not None
                    and self._relocalized_stamp_ns == self._last_echo_stamp_ns)
        try:
            result = fuse_map_to_odom(
                rtab_pose, echo_pose, self.config, echo_relocalized=verified)
            self._rtab_gate_streak = 0
            self._rtab_gate_candidate = None
        except ValueError:
            if float(self.config.echo_weight) == 0.0:
                # RTAB-only long runs: a correct correction can exceed the
                # 0.4 m absolute gate. Accept it only after 3 consistent
                # frames and only within a 2.0 m / 0.15 rad hard cap.
                candidate = rtab_pose.copy()
                if (self._rtab_gate_candidate is None
                        or float(np.linalg.norm(candidate[:2] - self._rtab_gate_candidate[:2])) > 0.30
                        or abs(wrap_angle(float(candidate[2] - self._rtab_gate_candidate[2]))) > 0.10):
                    self._rtab_gate_candidate = candidate
                    self._rtab_gate_streak = 1
                else:
                    self._rtab_gate_streak += 1
                if self._rtab_gate_streak >= 3:
                    try:
                        result = fuse_map_to_odom(
                            rtab_pose, echo_pose, self._relaxed_rtab_config, echo_relocalized=verified)
                        self._rtab_gate_streak = 0
                        self._rtab_gate_candidate = None
                    except ValueError:
                        self.source_gate_rejections += 1
                        return
                else:
                    self.source_gate_rejections += 1
                    return
            else:
                self.source_gate_rejections += 1
                return
        self.source_counts[result.source] = self.source_counts.get(result.source, 0) + 1
        if result.discrepancy_translation_m is not None:
            self.max_discrepancy_translation_m = max(
                self.max_discrepancy_translation_m, result.discrepancy_translation_m)
        if result.discrepancy_rotation_rad is not None:
            self.max_discrepancy_rotation_rad = max(
                self.max_discrepancy_rotation_rad, result.discrepancy_rotation_rad)

        if result.source in ("rtab_only", "discrepancy_rtab_selected"):
            translation = rtab_translation.copy()
            quat = rtab_quat.copy()
        elif result.source == "fused":
            from scipy.spatial.transform import Rotation

            roll, pitch, _ = Rotation.from_quat(rtab_quat).as_euler("xyz")
            translation = np.array([
                float(result.pose[0]), float(result.pose[1]),
                float(rtab_translation[2])], dtype=float)
            quat = Rotation.from_euler(
                "xyz", [float(roll), float(pitch), float(result.pose[2])]).as_quat()
        else:
            translation = np.array([
                float(result.pose[0]), float(result.pose[1]), 0.0], dtype=float)
            quat = np.array([0.0, 0.0, math.sin(result.pose[2] / 2.0),
                             math.cos(result.pose[2] / 2.0)])

        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import TransformStamped

        message = self._tf_message_type()
        transform = TransformStamped()
        transform.header.stamp = Time(
            sec=int(output_stamp_ns // 1_000_000_000),
            nanosec=int(output_stamp_ns % 1_000_000_000),
        )
        transform.header.frame_id = MAP_FRAME
        transform.child_frame_id = ODOM_FRAME
        transform.transform.translation.x = float(translation[0])
        transform.transform.translation.y = float(translation[1])
        transform.transform.translation.z = float(translation[2])
        transform.transform.rotation.x = float(quat[0])
        transform.transform.rotation.y = float(quat[1])
        transform.transform.rotation.z = float(quat[2])
        transform.transform.rotation.w = float(quat[3])
        message.transforms = [transform]
        self._publisher.publish(message)
        self.published += 1
        self._last_fused_pose = result.pose.copy()
        self._last_output_transform = np.r_[translation, quat]
        if self.first_stamp_ns is None:
            self.first_stamp_ns = output_stamp_ns
        self.last_stamp_ns = output_stamp_ns

        if self._trace_file is not None:
            line = {
                "stamp_ns": output_stamp_ns,
                "rtab_stamp_ns": rtab_stamp_ns,
                "source": result.source,
                "echo_stale": echo_stale,
                "echo_relocalized": verified,
                "echo_update_stale": echo_update_stale,
                "rtab_pose": [round(float(v), 6) for v in rtab_pose],
                "echo_pose": (None if echo_pose is None
                              else [round(float(v), 6) for v in echo_pose]),
                "fused_pose": [round(float(v), 6) for v in result.pose],
                "discrepancy_translation_m": result.discrepancy_translation_m,
                "discrepancy_rotation_rad": result.discrepancy_rotation_rad,
                "z_m": round(float(translation[2]), 6),
            }
            self._trace_file.write(json.dumps(line, sort_keys=True) + "\n")
            self._trace_file.flush()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> dict:
        self.node.destroy_subscription(self._rtab_subscription)
        self.node.destroy_subscription(self._echo_subscription)
        self.node.destroy_subscription(self._reloc_subscription)
        self.node.destroy_publisher(self._publisher)
        self.node.destroy_node()
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None
        summary = {
            "rtab_tf_topic": self.rtab_tf_topic,
            "echo_tf_topic": self.echo_tf_topic,
            "out_tf_topic": self.out_tf_topic,
            "frame_pair": [MAP_FRAME, ODOM_FRAME],
            "config": asdict(self.config),
            "max_echo_age_s": self.max_echo_age_s,
            "max_echo_update_age_s": self.max_echo_update_age_s,
            "rtab_messages": self.rtab_messages,
            "echo_messages": self.echo_messages,
            "published": self.published,
            "source_counts": self.source_counts,
            "stale_echo_publishes": self.stale_echo_publishes,
            "stale_echo_update_publishes": self.stale_echo_update_publishes,
            "source_gate_rejections": self.source_gate_rejections,
            "rtab_step_rejections": self.rtab_step_rejections,
            "max_discrepancy_translation_m": round(
                self.max_discrepancy_translation_m, 6),
            "max_discrepancy_rotation_rad": round(
                self.max_discrepancy_rotation_rad, 6),
            "echo_first_correction_stamp_ns": self.echo_first_correction_stamp_ns,
            "first_stamp_ns": self.first_stamp_ns,
            "last_stamp_ns": self.last_stamp_ns,
            "last_rtab_pose": (None if self._last_rtab is None
                               else [round(float(v), 6) for v in self._last_rtab[3]]),
            "last_echo_pose": (None if self._last_echo_pose is None
                               else [round(float(v), 6) for v in self._last_echo_pose]),
            "last_fused_pose": (None if self._last_fused_pose is None
                                else [round(float(v), 6) for v in self._last_fused_pose]),
        }
        if self._summary_path is not None:
            self._summary_path.parent.mkdir(parents=True, exist_ok=True)
            self._summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtab-tf-topic", default=DEFAULT_RTAB_TF_TOPIC)
    parser.add_argument("--echo-tf-topic", default=DEFAULT_ECHO_TF_TOPIC)
    parser.add_argument("--out-tf-topic", default=DEFAULT_OUT_TF_TOPIC)
    parser.add_argument("--echo-weight", type=float, default=0.5)
    parser.add_argument("--trusted-echo-relocalization", action="store_true",
                        help="verified Echo relocalization corrections override RTAB when they disagree")
    parser.add_argument("--max-echo-age-s", type=float, default=1.5)
    parser.add_argument("--max-echo-update-age-s", type=float, default=None,
                        help="fallback to RTAB when Echo correction has not changed for this many seconds (default off)")
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    node = UnifiedMapTfNode(
        rtab_tf_topic=args.rtab_tf_topic,
        echo_tf_topic=args.echo_tf_topic,
        out_tf_topic=args.out_tf_topic,
        config=MapFusionConfig(
            echo_weight=args.echo_weight,
            trusted_echo_relocalization=bool(args.trusted_echo_relocalization)),
        max_echo_age_s=args.max_echo_age_s,
        max_echo_update_age_s=args.max_echo_update_age_s,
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
