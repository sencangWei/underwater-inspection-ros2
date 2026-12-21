"""ROS 2 consumer for the canonical ``b0_msgs/SonarScan`` Echo topic.

It subscribes to ``/b0/sensors/sonar/echo/scan``, reconstructs the contract
``SonarScan``, runs the legacy-measurement compatibility hook, and records
throughput / source-timestamp / callback timing diagnostics for shadow runs.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Callable

_SRC = Path(__file__).resolve().parents[3]
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.adapters.ros2.scan_codec import from_ros_message
from b0.contracts import SonarScan
from b0.localization.compat import to_legacy_echo_measurements

DEFAULT_SCAN_TOPIC = "/b0/sensors/sonar/echo/scan"


def _percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * p / 100.0
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


class EchoScanConsumer:
    """Subscribe to canonical SonarScan messages and exercise the hook."""

    def __init__(
        self,
        *,
        node_name: str = "b0_echo_scan_consumer",
        topic: str = DEFAULT_SCAN_TOPIC,
        trace_path: Path | None = None,
        summary_path: Path | None = None,
        on_scan: Callable[[SonarScan], None] | None = None,
    ) -> None:
        import rclpy
        from b0_msgs.msg import SonarScan as RosSonarScan
        from rclpy.node import Node

        self._rclpy = rclpy
        self.topic = topic
        self.on_scan = on_scan
        self.frame_count = 0
        self.valid_beams = 0
        self.compat_measurements = 0
        self.decode_errors = 0
        self.first_error: str | None = None
        self.timestamp_regressions = 0
        self._first_stamp_ns: int | None = None
        self._last_stamp_ns: int | None = None
        self._last_receive_ns: int | None = None
        self._max_gap_ns = 0
        self._callback_ns: list[float] = []
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")
        self.node = Node(node_name)
        self._subscription = self.node.create_subscription(
            RosSonarScan, self.topic, self._on_scan, 10)

    def _on_scan(self, msg) -> None:
        receive_ns = time.monotonic_ns()
        try:
            scan = from_ros_message(msg)
        except Exception as exc:
            self.decode_errors += 1
            if self.first_error is None:
                self.first_error = f"{type(exc).__name__}: {exc}"
            return
        callback_ns = time.monotonic_ns() - receive_ns
        if self._first_stamp_ns is None:
            self._first_stamp_ns = scan.stamp_ns
        if self._last_stamp_ns is not None and scan.stamp_ns <= self._last_stamp_ns:
            self.timestamp_regressions += 1
        if self._last_receive_ns is not None:
            self._max_gap_ns = max(self._max_gap_ns, receive_ns - self._last_receive_ns)
        self._last_stamp_ns = scan.stamp_ns
        self._last_receive_ns = receive_ns
        self._callback_ns.append(callback_ns / 1e6)

        self.frame_count += 1
        valid = int(scan.valid_mask.sum())
        self.valid_beams += valid
        measurements = to_legacy_echo_measurements(scan)
        self.compat_measurements += len(measurements)
        if self.on_scan is not None:
            self.on_scan(scan)
        if self._trace_file is not None:
            finite = scan.ranges_m[scan.valid_mask]
            line = {
                "frame": self.frame_count,
                "stamp_ns": scan.stamp_ns,
                "receive_monotonic_ns": receive_ns,
                "callback_us": callback_ns / 1000.0,
                "valid_beams": valid,
                "min_range_m": float(finite.min()) if finite.size else None,
                "max_range_m": float(finite.max()) if finite.size else None,
                "legacy_measurements": len(measurements),
            }
            self._trace_file.write(json.dumps(line, sort_keys=True) + "\n")
            self._trace_file.flush()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> dict:
        self.node.destroy_subscription(self._subscription)
        self.node.destroy_node()
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None
        summary = {
            "topic": self.topic,
            "frames": self.frame_count,
            "valid_beams": self.valid_beams,
            "compat_measurements": self.compat_measurements,
            "decode_errors": self.decode_errors,
            "first_error": self.first_error,
            "timestamp_regressions": self.timestamp_regressions,
            "max_receive_gap_ms": self._max_gap_ns / 1e6,
            "callback_ms_p50": _percentile(self._callback_ns, 50.0),
            "callback_ms_p95": _percentile(self._callback_ns, 95.0),
            "callback_ms_max": max(self._callback_ns) if self._callback_ns else None,
            "first_stamp_ns": self._first_stamp_ns,
            "last_stamp_ns": self._last_stamp_ns,
        }
        if self._summary_path is not None:
            self._summary_path.parent.mkdir(parents=True, exist_ok=True)
            self._summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default=DEFAULT_SCAN_TOPIC)
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    consumer = EchoScanConsumer(
        topic=args.topic,
        trace_path=args.trace,
        summary_path=args.summary,
    )
    try:
        consumer.spin()
    except KeyboardInterrupt:
        pass
    finally:
        summary = consumer.close()
        print(json.dumps(summary, sort_keys=True), flush=True)
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
