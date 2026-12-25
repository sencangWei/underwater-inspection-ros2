"""ROS 2 publisher for canonical Omniscan3D side-scan SonarScan topics.

Publishes one standard ``b0_msgs/SonarScan`` stream per simulated side
(port/starboard) so the acoustic pose-graph node can merge Echo and Omni
observations without importing legacy image decoders.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

_SRC = Path(__file__).resolve().parents[3]
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.adapters.ros2.scan_codec import to_ros_message
from b0.adapters.sim_stonefish.omni_adapter import (
    OMNISCAN3D_SCAN_TOPICS,
    OMNISCAN3D_TOPICS,
    OMNISCAN_SIDES,
    decode_omni_message,
    omni_profile,
)


def _percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * p / 100.0
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


class StonefishOmniScanNode:
    def __init__(
        self,
        *,
        node_name: str = "b0_omni_scan_publisher",
        min_peak: float = 18.0,
        trace_path: Path | None = None,
        summary_path: Path | None = None,
    ) -> None:
        import rclpy
        from b0_msgs.msg import SonarScan as RosSonarScan
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self._rclpy = rclpy
        self.min_peak = float(min_peak)
        self.profiles = {side: omni_profile(side) for side in OMNISCAN_SIDES}
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")
        self.node = Node(node_name)
        self._scan_publishers = {}
        self._subscriptions = []
        for side, image_topic, scan_topic in zip(
                OMNISCAN_SIDES, OMNISCAN3D_TOPICS, OMNISCAN3D_SCAN_TOPICS):
            self._scan_publishers[side] = self.node.create_publisher(
                RosSonarScan, scan_topic, 10)
            self._subscriptions.append(self.node.create_subscription(
                Image, image_topic,
                lambda msg, side=side: self._on_image(side, msg),
                qos_profile_sensor_data))
        self.stats = {
            side: {"frames": 0, "valid_beams": 0, "published": 0,
                   "decode_errors": 0, "timestamp_regressions": 0,
                   "first_error": None, "first_stamp_ns": None,
                   "last_stamp_ns": None, "decode_ms": [], "publish_ms": [],
                   "last_receive_ns": None, "max_gap_ns": 0}
            for side in OMNISCAN_SIDES
        }

    def _on_image(self, side: str, msg) -> None:
        receive_ns = time.monotonic_ns()
        started = time.perf_counter()
        try:
            scan = decode_omni_message(
                msg, side=side, min_peak=self.min_peak)
        except Exception as exc:
            stat = self.stats[side]
            stat["decode_errors"] += 1
            if stat["first_error"] is None:
                stat["first_error"] = f"{type(exc).__name__}: {exc}"
            return
        stat = self.stats[side]
        decode_ms = (time.perf_counter() - started) * 1000.0
        if stat["first_stamp_ns"] is None:
            stat["first_stamp_ns"] = scan.stamp_ns
        if stat["last_stamp_ns"] is not None and scan.stamp_ns <= stat["last_stamp_ns"]:
            stat["timestamp_regressions"] += 1
            return
        if stat["last_receive_ns"] is not None:
            stat["max_gap_ns"] = max(stat["max_gap_ns"],
                                     receive_ns - stat["last_receive_ns"])
        stat["last_stamp_ns"] = scan.stamp_ns
        stat["last_receive_ns"] = receive_ns
        stat["frames"] += 1
        stat["valid_beams"] += int(scan.valid_mask.sum())
        stat["decode_ms"].append(decode_ms)
        publish_started = time.perf_counter()
        self._scan_publishers[side].publish(to_ros_message(scan))
        stat["publish_ms"].append((time.perf_counter() - publish_started) * 1000.0)
        stat["published"] += 1
        if self._trace_file is not None:
            finite = scan.ranges_m[scan.valid_mask]
            self._trace_file.write(json.dumps({
                "side": side,
                "stamp_ns": scan.stamp_ns,
                "receive_monotonic_ns": receive_ns,
                "decode_ms": decode_ms,
                "valid_beams": int(scan.valid_mask.sum()),
                "min_range_m": float(finite.min()) if finite.size else None,
                "max_range_m": float(finite.max()) if finite.size else None,
            }, sort_keys=True) + "\n")
            self._trace_file.flush()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> dict:
        for subscription in self._subscriptions:
            self.node.destroy_subscription(subscription)
        for publisher in self._scan_publishers.values():
            self.node.destroy_publisher(publisher)
        self.node.destroy_node()
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None
        summary_sides = {}
        for side, stat in self.stats.items():
            summary_sides[side] = {
                "topic": OMNISCAN3D_TOPICS[OMNISCAN_SIDES.index(side)],
                "scan_topic": OMNISCAN3D_SCAN_TOPICS[OMNISCAN_SIDES.index(side)],
                "frames": stat["frames"],
                "valid_beams": stat["valid_beams"],
                "published": stat["published"],
                "decode_errors": stat["decode_errors"],
                "timestamp_regressions": stat["timestamp_regressions"],
                "first_error": stat["first_error"],
                "first_stamp_ns": stat["first_stamp_ns"],
                "last_stamp_ns": stat["last_stamp_ns"],
                "max_receive_gap_ms": stat["max_gap_ns"] / 1e6,
                "decode_ms_p50": _percentile(stat["decode_ms"], 50.0),
                "decode_ms_p95": _percentile(stat["decode_ms"], 95.0),
                "decode_ms_max": max(stat["decode_ms"]) if stat["decode_ms"] else None,
                "publish_ms_p50": _percentile(stat["publish_ms"], 50.0),
                "publish_ms_p95": _percentile(stat["publish_ms"], 95.0),
                "publish_ms_max": max(stat["publish_ms"]) if stat["publish_ms"] else None,
            }
        summary = {"sensors": summary_sides}
        if self._summary_path is not None:
            self._summary_path.parent.mkdir(parents=True, exist_ok=True)
            self._summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--min-peak", type=float, default=18.0)
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    node = StonefishOmniScanNode(
        min_peak=args.min_peak, trace_path=args.trace,
        summary_path=args.summary)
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
