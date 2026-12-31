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
from dataclasses import asdict, replace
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
from b0.localization.rtab_loop_link import build_rtab_loop_link, nearest_node, rtab_link_z

DEFAULT_SCAN_TOPIC = "/b0/sensors/sonar/echo/scan"
DEFAULT_ODOM_TOPIC = "/stage3/provisional/odometry"
DEFAULT_TF_TOPIC = "/stage3/echo_pose_graph/map_to_odom"
DEFAULT_RTAB_INFO_TOPIC = "/stage3/map/info"
DEFAULT_RTAB_ADD_LINK_SERVICE = "/stage3/map/rtabmap/add_link"
DEFAULT_RTAB_NODE_TOLERANCE_S = 0.35
RTAB_PENDING_TIMEOUT_S = 15.0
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


def _mapping_pose(msg) -> np.ndarray | None:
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
    # Keep the planar tracker input first. The remaining entries are the
    # pressure-backed height and the last row of R_odom_body for RTAB links.
    scale = 2.0 / (norm * norm)
    up_x = scale * (q.x * q.z - q.w * q.y)
    up_y = scale * (q.y * q.z + q.w * q.x)
    up_z = 1.0 - scale * (q.x * q.x + q.y * q.y)
    return np.array([p.x, p.y, yaw, p.z, up_x, up_y, up_z], dtype=float)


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
        rtab_add_link: bool = False,
        rtab_info_topic: str = DEFAULT_RTAB_INFO_TOPIC,
        rtab_add_link_service: str = DEFAULT_RTAB_ADD_LINK_SERVICE,
        rtab_node_time_tolerance_s: float = DEFAULT_RTAB_NODE_TOLERANCE_S,
        rtab_link_min_interval_s: float = 0.0,
        extra_scan_topics: tuple[str, ...] = (),
        extra_scan_sync_tolerance_s: float = 0.08,
        extra_scan_wait_s: float = 0.08,
        keyframes_out: Path | None = None,
    ) -> None:
        import rclpy
        from b0_msgs.msg import SonarScan as RosSonarScan
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Int64
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from tf2_msgs.msg import TFMessage

        self._rclpy = rclpy
        self.config = EchoPoseGraphConfig() if config is None else config
        self.tracker = EchoPoseGraphOnline(self.config)
        self.scan_topic = scan_topic
        self.odom_topic = odom_topic
        self.tf_topic = tf_topic
        self.rtab_add_link = bool(rtab_add_link)
        self.rtab_info_topic = rtab_info_topic
        self.rtab_add_link_service = rtab_add_link_service
        self.rtab_node_tolerance_ns = int(round(float(rtab_node_time_tolerance_s) * 1e9))
        if self.rtab_node_tolerance_ns < 0:
            raise ValueError("rtab node time tolerance cannot be negative")
        self.rtab_link_min_interval_s = float(rtab_link_min_interval_s)
        if self.rtab_link_min_interval_s < 0:
            raise ValueError("rtab link min interval cannot be negative")
        self.rtab_links_throttled = 0
        self._rtab_last_queue_monotonic: float | None = None
        self.rtab_nodes_seen = 0
        self.rtab_links_queued = 0
        self.rtab_links_sent = 0
        self.rtab_links_failed = 0
        self.rtab_links_no_node = 0
        self.rtab_links_not_in_wm = 0
        self.rtab_links_duplicates = 0
        self.rtab_links_timed_out = 0
        self.rtab_service_unavailable = 0
        self.rtab_wm_nodes_last = 0
        self.rtab_last_link: dict | None = None
        self._rtab_node_stamps: list[int] = []
        self._rtab_node_ids: list[int] = []
        self._rtab_wm_ids: set[int] = set()
        self._rtab_link_pairs_sent: set[tuple[int, int]] = set()
        self._rtab_latest_stamp_ns = 0
        self._rtab_pending: list[tuple[object, float]] = []
        self._rtab_info_subscription = None
        self._rtab_add_link_client = None
        self._rtab_add_link_type = None
        self._rtab_info_type = None
        self.extra_scan_topics = tuple(
            dict.fromkeys(str(topic) for topic in extra_scan_topics if str(topic)))
        self.extra_scan_sync_tolerance_ns = int(round(float(extra_scan_sync_tolerance_s) * 1e9))
        self.extra_scan_wait_ns = int(round(float(extra_scan_wait_s) * 1e9))
        if self.extra_scan_sync_tolerance_ns < 0 or self.extra_scan_wait_ns < 0:
            raise ValueError("extra scan sync limits cannot be negative")
        self._extra_scans: dict[str, deque] = {
            topic: deque(maxlen=40) for topic in self.extra_scan_topics}
        self._extra_last_stamps: dict[str, int] = {}
        self._extra_subscriptions = []
        self.extra_scan_stats = {
            topic: {"received": 0, "decode_errors": 0, "timestamp_regressions": 0,
                    "matched": 0, "missed": 0, "points": 0}
            for topic in self.extra_scan_topics}
        self._sync_timer = None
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
        self._safe_relocalized = False
        self._step_ms: list[float] = []
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._keyframes_out = None if keyframes_out is None else Path(keyframes_out)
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
        for topic in self.extra_scan_topics:
            self._extra_subscriptions.append(self.node.create_subscription(
                RosSonarScan, topic,
                lambda msg, topic=topic: self._on_extra_scan(topic, msg), 10))
        self._sync_timer = self.node.create_timer(0.02, self._drain_pending_scans)
        self._tf_publisher = self.node.create_publisher(TFMessage, self.tf_topic, 10)
        self._reloc_publisher = self.node.create_publisher(
            Int64, self.tf_topic + "/relocalized_stamp", 10)
        self._tf_message_type = TFMessage
        if self.rtab_add_link:
            from rtabmap_msgs.msg import Info as RtabInfo
            from rtabmap_msgs.srv import AddLink as RtabAddLink

            self._rtab_info_type = RtabInfo
            self._rtab_add_link_type = RtabAddLink
            self._rtab_info_subscription = self.node.create_subscription(
                RtabInfo, self.rtab_info_topic, self._on_rtab_info, 10)
            self._rtab_add_link_client = self.node.create_client(
                RtabAddLink, self.rtab_add_link_service)

    def _on_odom(self, msg) -> None:
        tick = _odom_source_ns(msg.header)
        if msg.header.frame_id != ODOM_FRAME:
            self.odom_errors += 1
            return
        pose = _mapping_pose(msg)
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
        if len(self._odom_stamps) > 20000:
            self._odom_stamps = self._odom_stamps[-18000:]
            self._odom_poses = self._odom_poses[-18000:]
        self._drain_pending_scans()
        if self.rtab_add_link:
            self._resolve_rtab_links(time.monotonic())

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
        height = p0[3] + fraction * (p1[3] - p0[3])
        up = p0[4:] + fraction * (p1[4:] - p0[4:])
        norm = np.linalg.norm(up)
        if norm < 1e-6:
            return None
        return np.array([x, y, yaw, height, *(up / norm)], dtype=float)

    def _on_rtab_info(self, msg) -> None:
        if not self.rtab_add_link:
            return
        stamp_ns = _odom_source_ns(msg.header)
        ref_id = int(getattr(msg, "ref_id", 0))
        if stamp_ns <= 0 or ref_id <= 0:
            return
        wm_state = getattr(msg, "wm_state", None)
        if wm_state is not None and len(wm_state) > 0:
            self._rtab_wm_ids = {int(node_id) for node_id in wm_state if int(node_id) > 0}
            self.rtab_wm_nodes_last = len(self._rtab_wm_ids)
        if ref_id not in self._rtab_node_ids:
            index = bisect_left(self._rtab_node_stamps, stamp_ns)
            self._rtab_node_stamps.insert(index, stamp_ns)
            self._rtab_node_ids.insert(index, ref_id)
            self.rtab_nodes_seen += 1
        if stamp_ns > self._rtab_latest_stamp_ns:
            self._rtab_latest_stamp_ns = stamp_ns
        self._resolve_rtab_links(time.monotonic())

    def _queue_rtab_link(self, closure) -> None:
        if not self.rtab_add_link or closure is None:
            return
        now = time.monotonic()
        if (self.rtab_link_min_interval_s > 0
                and self._rtab_last_queue_monotonic is not None
                and now - self._rtab_last_queue_monotonic < self.rtab_link_min_interval_s):
            self.rtab_links_throttled += 1
            return
        self._rtab_last_queue_monotonic = now
        self._rtab_pending.append((closure, now))
        self.rtab_links_queued += 1
        self._resolve_rtab_links(now)

    def _resolve_rtab_links(self, now: float) -> None:
        if not self.rtab_add_link or not self._rtab_pending:
            return
        pending: list[tuple[object, float]] = []
        for closure, queued_at in self._rtab_pending:
            if now - queued_at > RTAB_PENDING_TIMEOUT_S:
                self.rtab_links_timed_out += 1
                continue
            keyframes = self.tracker.keyframes
            if not (0 <= closure.target_index < len(keyframes)
                    and 0 <= closure.source_index < len(keyframes)):
                self.rtab_links_failed += 1
                continue
            target_kf = keyframes[closure.target_index]
            source_kf = keyframes[closure.source_index]
            needed_stamp = max(target_kf.stamp_ns, source_kf.stamp_ns)
            # Wait until the RTAB node stream has bracketed the keyframe stamps,
            # so a premature match cannot pick the older neighbor too early.
            if self._rtab_latest_stamp_ns < needed_stamp + self.rtab_node_tolerance_ns:
                pending.append((closure, queued_at))
                continue
            allowed_ids = self._rtab_wm_ids or None
            target_match = nearest_node(
                self._rtab_node_stamps, self._rtab_node_ids,
                target_kf.stamp_ns, self.rtab_node_tolerance_ns,
                allowed_ids=allowed_ids)
            source_match = nearest_node(
                self._rtab_node_stamps, self._rtab_node_ids,
                source_kf.stamp_ns, self.rtab_node_tolerance_ns,
                allowed_ids=allowed_ids)
            if target_match is None or source_match is None:
                if allowed_ids is not None:
                    raw_target = nearest_node(
                        self._rtab_node_stamps, self._rtab_node_ids,
                        target_kf.stamp_ns, self.rtab_node_tolerance_ns)
                    raw_source = nearest_node(
                        self._rtab_node_stamps, self._rtab_node_ids,
                        source_kf.stamp_ns, self.rtab_node_tolerance_ns)
                    if raw_target is not None or raw_source is not None:
                        self.rtab_links_not_in_wm += 1
                        continue
                if now - queued_at > 1.5:
                    self.rtab_links_no_node += 1
                else:
                    pending.append((closure, queued_at))
                continue
            if target_match[0] == source_match[0]:
                self.rtab_links_no_node += 1
                continue
            target_node_id, target_node_stamp = target_match
            source_node_id, source_node_stamp = source_match
            pair = (source_node_id, target_node_id)
            if pair in self._rtab_link_pairs_sent:
                self.rtab_links_duplicates += 1
                continue
            target_node_pose = self._odom_at(target_node_stamp)
            source_node_pose = self._odom_at(source_node_stamp)
            if target_node_pose is None or source_node_pose is None:
                pending.append((closure, queued_at))
                continue
            try:
                link = build_rtab_loop_link(
                    target_node_id=target_node_id,
                    source_node_id=source_node_id,
                    target_node_raw_pose=target_node_pose[:3],
                    source_node_raw_pose=source_node_pose[:3],
                    closure=closure,
                    keyframes=keyframes,
                    raw_poses=self.tracker.raw_poses,
                    config=self.config,
                )
                link_z = rtab_link_z(
                    link.pose[:2], source_node_pose[3], target_node_pose[3], source_node_pose[4:])
            except ValueError:
                self.rtab_links_failed += 1
                continue
            if (self._rtab_add_link_client is None
                    or not self._rtab_add_link_client.service_is_ready()):
                self.rtab_service_unavailable += 1
                pending.append((closure, queued_at))
                continue
            request = self._rtab_add_link_type.Request()
            request.link.from_id = link.from_id
            request.link.to_id = link.to_id
            request.link.type = link.type
            request.link.transform.translation.x = float(link.pose[0])
            request.link.transform.translation.y = float(link.pose[1])
            request.link.transform.translation.z = link_z
            yaw = float(wrap_angle(float(link.pose[2])))
            request.link.transform.rotation.x = 0.0
            request.link.transform.rotation.y = 0.0
            request.link.transform.rotation.z = math.sin(yaw * 0.5)
            request.link.transform.rotation.w = math.cos(yaw * 0.5)
            request.link.information = link.information.reshape(-1).tolist()
            future = self._rtab_add_link_client.call_async(request)
            future.add_done_callback(self._on_rtab_link_done)
            self._rtab_link_pairs_sent.add(pair)
            self.rtab_links_sent += 1
            self.rtab_last_link = {
                "from_id": link.from_id,
                "to_id": link.to_id,
                "pose": [float(v) for v in link.pose],
                "source_keyframe": int(closure.source_index),
                "target_keyframe": int(closure.target_index),
                "source_node_stamp_ns": int(source_node_stamp),
                "target_node_stamp_ns": int(target_node_stamp),
            }
        self._rtab_pending = pending

    def _on_rtab_link_done(self, future) -> None:
        try:
            future.result()
        except Exception:
            self.rtab_links_failed += 1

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
        if self._safe_relocalized:
            from std_msgs.msg import Int64
            self._reloc_publisher.publish(Int64(data=int(stamp_ns)))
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
        if len(self._pending_scans) == self._pending_scans.maxlen:
            self.pending_scans_dropped += 1
        self._pending_scans.append((scan, receive_ns))
        self._drain_pending_scans()

    def _on_extra_scan(self, topic: str, msg) -> None:
        stat = self.extra_scan_stats[topic]
        try:
            scan = from_ros_message(msg)
        except Exception:
            stat["decode_errors"] += 1
            return
        if scan.stamp_ns <= self._extra_last_stamps.get(topic, -1):
            stat["timestamp_regressions"] += 1
            return
        self._extra_last_stamps[topic] = scan.stamp_ns
        points = echo_scan_to_xy_points(scan, self.config)
        queue = self._extra_scans[topic]
        queue.append((scan.stamp_ns, points))
        while queue and scan.stamp_ns - queue[0][0] > 1_000_000_000:
            queue.popleft()
        stat["received"] += 1
        stat["points"] += len(points)
        self._drain_pending_scans()

    def _extras_ready(self, stamp_ns: int) -> bool:
        for queue in self._extra_scans.values():
            if not queue:
                return False
            if min(abs(item[0] - stamp_ns) for item in queue) > self.extra_scan_sync_tolerance_ns:
                return False
        return True

    def _take_extra_points(self, stamp_ns: int) -> list[np.ndarray]:
        collected = []
        for topic, queue in self._extra_scans.items():
            if not queue:
                self.extra_scan_stats[topic]["missed"] += 1
                continue
            candidates = [(abs(item[0] - stamp_ns), index, item)
                          for index, item in enumerate(queue)]
            distance, index, item = min(candidates, key=lambda value: (value[0], value[1]))
            if distance <= self.extra_scan_sync_tolerance_ns:
                collected.append(item[1])
                del queue[index]
                self.extra_scan_stats[topic]["matched"] += 1
            else:
                self.extra_scan_stats[topic]["missed"] += 1
        return collected

    def _drain_pending_scans(self) -> None:
        now_ns = time.monotonic_ns()
        while self._pending_scans:
            scan, receive_ns = self._pending_scans[0]
            if not self._odom_stamps or scan.stamp_ns > self._odom_stamps[-1]:
                break
            if (self.extra_scan_topics
                    and now_ns - receive_ns < self.extra_scan_wait_ns
                    and not self._extras_ready(scan.stamp_ns)):
                break
            self._pending_scans.popleft()
            self._process_scan(scan, receive_ns)

    def _process_scan(self, scan, receive_ns: int) -> None:
        pose = self._odom_at(scan.stamp_ns)
        if pose is None:
            self.missing_pose += 1
            return
        points = echo_scan_to_xy_points(scan, self.config)
        if self.extra_scan_topics:
            extras = self._take_extra_points(scan.stamp_ns)
            if extras:
                points = (np.vstack((points, *extras)) if len(points)
                          else np.vstack(extras))
        if len(points) < self.config.min_sample_points:
            self.low_point_scans += 1
        started = time.perf_counter()
        update = self.tracker.add_scan(scan.stamp_ns, pose[:3], points)
        step_ms = (time.perf_counter() - started) * 1000.0
        self._step_ms.append(step_ms)
        if update.keyframe_index is None or update.correction is None:
            return

        if self.rtab_add_link and update.new_closure is not None:
            self._queue_rtab_link(update.new_closure)
        correction_meta: EchoMapCorrection = update.correction
        correction = np.asarray(correction_meta.pose, dtype=float)
        gate_ok = correction_within_gate(correction, self.config)
        if gate_ok:
            self._latest_safe_correction = correction.copy()
            # The last accepted edge determines the held graph solution.
            # A scan can add both an ordinary loop and a relocalization.
            self._safe_relocalized = bool(
                correction_meta.loop_count and self.tracker.closures[-1].relocalization)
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
                "relocalized": self._safe_relocalized,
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
        if tail is not None and tail.new_closure is not None and self.rtab_add_link:
            self._queue_rtab_link(tail.new_closure)
        self.node.destroy_subscription(self._odom_subscription)
        self.node.destroy_subscription(self._scan_subscription)
        for subscription in self._extra_subscriptions:
            self.node.destroy_subscription(subscription)
        if self._sync_timer is not None:
            self.node.destroy_timer(self._sync_timer)
        if self._rtab_info_subscription is not None:
            self.node.destroy_subscription(self._rtab_info_subscription)
        if self._rtab_add_link_client is not None:
            self.node.destroy_client(self._rtab_add_link_client)
        self.node.destroy_publisher(self._tf_publisher)
        self.node.destroy_publisher(self._reloc_publisher)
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
            "relocalizations": self.tracker.relocalizations,
            "gate_rejections": self.gate_rejections,
            "tail_flush_keyframe": None if tail is None else tail.keyframe_index,
            "step_ms_p50": _percentile(self._step_ms, 50.0),
            "step_ms_p95": _percentile(self._step_ms, 95.0),
            "step_ms_max": max(self._step_ms) if self._step_ms else None,
            "first_stamp_ns": self._first_stamp_ns,
            "last_stamp_ns": self._last_stamp_ns,
            "latest_correction_pose": [
                float(v) for v in self._latest_safe_correction],
            "rtab_add_link": self.rtab_add_link,
            "rtab_info_topic": self.rtab_info_topic,
            "rtab_add_link_service": self.rtab_add_link_service,
            "rtab_node_tolerance_s": self.rtab_node_tolerance_ns * 1e-9,
            "rtab_nodes_seen": self.rtab_nodes_seen,
            "rtab_link_min_interval_s": self.rtab_link_min_interval_s,
            "rtab_links_throttled": self.rtab_links_throttled,
            "rtab_links_queued": self.rtab_links_queued,
            "rtab_links_sent": self.rtab_links_sent,
            "rtab_links_failed": self.rtab_links_failed,
            "rtab_links_no_node": self.rtab_links_no_node,
            "rtab_links_not_in_wm": self.rtab_links_not_in_wm,
            "rtab_links_duplicates": self.rtab_links_duplicates,
            "rtab_wm_nodes_last": self.rtab_wm_nodes_last,
            "rtab_link_pairs_sent": len(self._rtab_link_pairs_sent),
            "rtab_links_timed_out": self.rtab_links_timed_out,
            "rtab_service_unavailable": self.rtab_service_unavailable,
            "rtab_links_pending": len(self._rtab_pending),
            "rtab_last_link": self.rtab_last_link,
            "extra_scan_topics": list(self.extra_scan_topics),
            "extra_scan_sync_tolerance_s": self.extra_scan_sync_tolerance_ns * 1e-9,
            "extra_scan_wait_s": self.extra_scan_wait_ns * 1e-9,
            "extra_scan_stats": self.extra_scan_stats,
        }
        if self._keyframes_out is not None:
            self._dump_keyframes()
        if self._summary_path is not None:
            self._summary_path.parent.mkdir(parents=True, exist_ok=True)
            self._summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary

    def _dump_keyframes(self) -> None:
        kfs = self.tracker.keyframes
        if not kfs:
            return
        stamps = np.asarray([k.stamp_ns for k in kfs], dtype=np.int64)
        raw = np.asarray([k.raw_pose for k in kfs], dtype=float)
        map_poses = self.tracker.map_poses
        if map_poses.shape != raw.shape:
            map_poses = raw.copy()
        points = np.vstack([k.points_xy_m for k in kfs]).astype(np.float32)
        offsets = np.cumsum([0] + [len(k.points_xy_m) for k in kfs]).astype(np.int64)
        self._keyframes_out.parent.mkdir(parents=True, exist_ok=True)
        tmp = self._keyframes_out.with_suffix('.tmp.npz')
        np.savez_compressed(tmp, stamps_ns=stamps, raw_poses=raw, map_poses=map_poses,
                            points_xy_m=points, offsets=offsets)
        tmp.replace(self._keyframes_out)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan-topic", default=DEFAULT_SCAN_TOPIC)
    parser.add_argument("--odom-topic", default=DEFAULT_ODOM_TOPIC)
    parser.add_argument("--tf-topic", default=DEFAULT_TF_TOPIC)
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    parser.add_argument("--rtab-add-link", action="store_true",
                        help="add verified Echo loop closures to RTAB-Map as user-closure links")
    parser.add_argument("--rtab-info-topic", default=DEFAULT_RTAB_INFO_TOPIC)
    parser.add_argument("--rtab-add-link-service", default=DEFAULT_RTAB_ADD_LINK_SERVICE)
    parser.add_argument("--rtab-node-time-tolerance-s", type=float,
                        default=DEFAULT_RTAB_NODE_TOLERANCE_S)
    parser.add_argument("--rtab-link-min-interval-s", type=float, default=0.0,
                        help="minimum monotonic interval between RTAB user-closure requests")
    parser.add_argument("--extra-scan-topic", action="append", default=[],
                        help="additional standard SonarScan topic (e.g. Omni port/stbd) merged into Echo keyframes")
    parser.add_argument("--extra-scan-sync-tolerance-s", type=float, default=0.08)
    parser.add_argument("--extra-scan-wait-s", type=float, default=0.08)
    parser.add_argument("--use-loop-yaw", action=argparse.BooleanOptionalAction,
                        default=None,
                        help="use acoustic ICP loop yaw corrections in the graph")
    parser.add_argument("--loop-max-translation-correction-m", type=float,
                        default=None,
                        help="override maximum accepted loop translation innovation")
    parser.add_argument("--loop-max-rotation-correction-rad", type=float,
                        default=None,
                        help="override maximum accepted loop yaw innovation")
    parser.add_argument("--min-intensity", type=float, default=None,
                        help="override Echo/Omni point minimum intensity")
    parser.add_argument("--loop-max-yaw-diff-deg", type=float, default=None,
                        help="override maximum raw yaw difference for loop candidates")
    parser.add_argument("--loop-max-candidates", type=int, default=None,
                        help="cap ICP loop candidates evaluated per keyframe (0=all)")
    parser.add_argument("--relocalization", action="store_true",
                        help="enable global Echo scan-to-map relocalization")
    parser.add_argument("--keyframes-out", type=Path, default=None,
                        help="write keyframe scans/poses npz at shutdown (offline analysis)")
    args, ros_args = parser.parse_known_args(argv)

    config_kwargs = {}
    if args.use_loop_yaw is not None:
        config_kwargs["use_loop_yaw"] = bool(args.use_loop_yaw)
    if args.loop_max_translation_correction_m is not None:
        config_kwargs["loop_max_translation_correction_m"] = float(
            args.loop_max_translation_correction_m)
    if args.loop_max_rotation_correction_rad is not None:
        config_kwargs["loop_max_rotation_correction_rad"] = float(
            args.loop_max_rotation_correction_rad)
    if args.min_intensity is not None:
        config_kwargs["min_intensity"] = float(args.min_intensity)
    if args.loop_max_yaw_diff_deg is not None:
        config_kwargs["loop_max_yaw_diff_rad"] = float(
            args.loop_max_yaw_diff_deg * 3.141592653589793 / 180.0)
    if args.loop_max_candidates is not None:
        config_kwargs["max_loop_candidates_per_keyframe"] = int(
            args.loop_max_candidates)
    config = EchoPoseGraphConfig(**config_kwargs) if config_kwargs else None
    if args.relocalization:
        base = config if config is not None else EchoPoseGraphConfig()
        config = replace(
            base, relocalization_enabled=True,
            correction_max_translation_m=max(
                base.correction_max_translation_m,
                max(base.reloc_max_translation_m, base.reloc_max_global_translation_m) + 0.5),
            correction_max_rotation_rad=max(
                base.correction_max_rotation_rad, base.reloc_max_rotation_rad + 0.1),
        )

    import rclpy

    rclpy.init(args=ros_args or None)
    node = EchoPoseGraphNode(
        scan_topic=args.scan_topic,
        odom_topic=args.odom_topic,
        tf_topic=args.tf_topic,
        config=config,
        trace_path=args.trace,
        summary_path=args.summary,
        rtab_add_link=args.rtab_add_link,
        rtab_info_topic=args.rtab_info_topic,
        rtab_add_link_service=args.rtab_add_link_service,
        rtab_node_time_tolerance_s=args.rtab_node_time_tolerance_s,
        rtab_link_min_interval_s=args.rtab_link_min_interval_s,
        extra_scan_topics=tuple(args.extra_scan_topic),
        extra_scan_sync_tolerance_s=args.extra_scan_sync_tolerance_s,
        extra_scan_wait_s=args.extra_scan_wait_s,
        keyframes_out=args.keyframes_out,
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
