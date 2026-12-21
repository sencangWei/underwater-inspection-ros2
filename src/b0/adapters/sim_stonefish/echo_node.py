"""ROS 2 subscription adapter for the Stonefish Echo image stream.

Can be run standalone as a shadow observer next to the legacy cloud node::

    python3 src/b0/adapters/sim_stonefish/echo_node.py \
        --trace echo_shadow.jsonl --summary echo_shadow_summary.json

It publishes canonical ``b0_msgs/SonarScan`` on
``/b0/sensors/sonar/echo/scan`` and records per-frame decode latency, source
timestamps, valid beam counts and legacy-compatible measurement counts.  It
does not modify any legacy topic.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Callable

import numpy as np

_SRC = Path(__file__).resolve().parents[3]
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.contracts import SensorProfile, SonarScan
from b0.localization.compat import to_legacy_echo_measurements

from b0.adapters.sim_stonefish.echo_adapter import decode_echo_message, echo_profile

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


def _optional_float(value: float | None) -> float:
    return 0.0 if value is None else float(value)


def scan_to_ros_message(scan: SonarScan):
    """Convert canonical ``SonarScan`` into ``b0_msgs/SonarScan``."""
    from b0_msgs.msg import SensorProfile as RosSensorProfile
    from b0_msgs.msg import SonarScan as RosSonarScan

    if scan.profile is None:
        raise ValueError("publishing SonarScan requires a SensorProfile")
    profile = scan.profile
    msg = RosSonarScan()
    msg.header.stamp.sec = scan.stamp_ns // 1_000_000_000
    msg.header.stamp.nanosec = scan.stamp_ns % 1_000_000_000
    msg.header.frame_id = scan.frame_id
    p = RosSensorProfile()
    p.sensor_id = profile.sensor_id
    p.sensor_type = profile.sensor_type
    p.topic = profile.topic
    p.frame_id = profile.frame_id
    p.source_frame_id = profile.source_frame_id or ""
    p.beams = int(profile.beams or 0)
    p.bins = int(profile.bins or 0)
    p.rate_hz = _optional_float(profile.rate_hz)
    p.horizontal_fov_rad = _optional_float(profile.horizontal_fov_rad)
    p.vertical_fov_rad = _optional_float(profile.vertical_fov_rad)
    p.range_min_m = _optional_float(profile.range_min_m)
    p.range_max_m = _optional_float(profile.range_max_m)
    p.mount_xyz_m = [float(v) for v in profile.mount_xyz_m]
    p.mount_rpy_rad = [float(v) for v in profile.mount_rpy_rad]
    p.hardware_vertical_fov_rad = _optional_float(profile.hardware_vertical_fov_rad)
    p.hardware_rate_hz = _optional_float(profile.hardware_rate_hz)
    msg.profile = p
    msg.ranges_m = scan.ranges_m.astype(np.float32).tolist()
    msg.azimuth_rad = scan.azimuth_rad.astype(np.float32).tolist()
    msg.elevation_rad = scan.elevation_rad.astype(np.float32).tolist()
    msg.intensities = scan.intensities.astype(np.float32).tolist()
    return msg


def ros_message_to_scan(msg) -> SonarScan:
    """Convert ``b0_msgs/SonarScan`` back into canonical ``SonarScan``."""
    p = msg.profile
    profile = SensorProfile(
        sensor_id=p.sensor_id,
        sensor_type=p.sensor_type,
        topic=p.topic,
        frame_id=p.frame_id,
        source_frame_id=p.source_frame_id or None,
        beams=int(p.beams) or None,
        bins=int(p.bins) or None,
        rate_hz=float(p.rate_hz) or None,
        horizontal_fov_rad=float(p.horizontal_fov_rad) or None,
        vertical_fov_rad=float(p.vertical_fov_rad) or None,
        range_min_m=float(p.range_min_m) or None,
        range_max_m=float(p.range_max_m) or None,
        mount_xyz_m=tuple(float(v) for v in p.mount_xyz_m),
        mount_rpy_rad=tuple(float(v) for v in p.mount_rpy_rad),
        hardware_vertical_fov_rad=float(p.hardware_vertical_fov_rad) or None,
        hardware_rate_hz=float(p.hardware_rate_hz) or None,
    )
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    return SonarScan(
        sensor_id=profile.sensor_id,
        stamp_ns=stamp_ns,
        frame_id=msg.header.frame_id,
        ranges_m=np.asarray(msg.ranges_m, dtype=float),
        azimuth_rad=np.asarray(msg.azimuth_rad, dtype=float),
        elevation_rad=np.asarray(msg.elevation_rad, dtype=float),
        intensities=np.asarray(msg.intensities, dtype=float),
        profile=profile,
    )


class StonefishEchoSubscription:
    """Subscribe to Stonefish Echo images and emit canonical ``SonarScan``."""

    def __init__(
        self,
        *,
        node_name: str = "b0_echo_adapter",
        topic: str | None = None,
        scan_topic: str | None = DEFAULT_SCAN_TOPIC,
        min_peak: float = 18.0,
        trace_path: Path | None = None,
        summary_path: Path | None = None,
        on_scan: Callable[[SonarScan], None] | None = None,
    ) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self._rclpy = rclpy
        self.profile = echo_profile()
        self.topic = self.profile.topic if topic is None else topic
        self.scan_topic = scan_topic
        self.min_peak = float(min_peak)
        self.on_scan = on_scan
        self.frame_count = 0
        self.valid_beams = 0
        self.compat_measurements = 0
        self.published_scans = 0
        self.decode_errors = 0
        self.first_error: str | None = None
        self.timestamp_regressions = 0
        self._first_stamp_ns: int | None = None
        self._last_stamp_ns: int | None = None
        self._last_receive_ns: int | None = None
        self._max_gap_ns = 0
        self._decode_ns: list[float] = []
        self._summary_path = None if summary_path is None else Path(summary_path)
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")
        self.node = Node(node_name)
        self._image_type = Image
        self._scan_publisher = None
        if self.scan_topic:
            from b0_msgs.msg import SonarScan as RosSonarScan

            self._scan_publisher = self.node.create_publisher(
                RosSonarScan, self.scan_topic, 10)
        self._subscription = self.node.create_subscription(
            Image, self.topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg) -> None:
        receive_ns = time.monotonic_ns()
        try:
            scan = decode_echo_message(msg, profile=self.profile, min_peak=self.min_peak)
        except Exception as exc:  # keep the shadow observer alive on malformed input
            self.decode_errors += 1
            if self.first_error is None:
                self.first_error = f"{type(exc).__name__}: {exc}"
            return
        decode_ns = time.monotonic_ns() - receive_ns
        if self._first_stamp_ns is None:
            self._first_stamp_ns = scan.stamp_ns
        if self._last_stamp_ns is not None and scan.stamp_ns <= self._last_stamp_ns:
            self.timestamp_regressions += 1
        if self._last_receive_ns is not None:
            self._max_gap_ns = max(self._max_gap_ns, receive_ns - self._last_receive_ns)
        self._last_stamp_ns = scan.stamp_ns
        self._last_receive_ns = receive_ns
        self._decode_ns.append(decode_ns / 1e6)

        self.frame_count += 1
        valid = int(scan.valid_mask.sum())
        self.valid_beams += valid
        measurements = to_legacy_echo_measurements(scan)
        self.compat_measurements += len(measurements)
        if self.on_scan is not None:
            self.on_scan(scan)
        if self._scan_publisher is not None:
            self._scan_publisher.publish(scan_to_ros_message(scan))
            self.published_scans += 1
        if self._trace_file is not None:
            finite = scan.ranges_m[scan.valid_mask]
            line = {
                "frame": self.frame_count,
                "stamp_ns": scan.stamp_ns,
                "receive_monotonic_ns": receive_ns,
                "decode_us": decode_ns / 1000.0,
                "valid_beams": valid,
                "min_range_m": float(finite.min()) if finite.size else None,
                "max_range_m": float(finite.max()) if finite.size else None,
                "legacy_measurements": len(measurements),
                "published": bool(self._scan_publisher is not None),
            }
            self._trace_file.write(json.dumps(line, sort_keys=True) + "\n")
            self._trace_file.flush()

    def spin(self) -> None:
        self._rclpy.spin(self.node)

    def close(self) -> dict:
        self.node.destroy_subscription(self._subscription)
        if self._scan_publisher is not None:
            self.node.destroy_publisher(self._scan_publisher)
        self.node.destroy_node()
        if self._trace_file is not None:
            self._trace_file.close()
            self._trace_file = None
        summary = {
            "topic": self.topic,
            "scan_topic": self.scan_topic,
            "frames": self.frame_count,
            "valid_beams": self.valid_beams,
            "compat_measurements": self.compat_measurements,
            "published_scans": self.published_scans,
            "decode_errors": self.decode_errors,
            "first_error": self.first_error,
            "timestamp_regressions": self.timestamp_regressions,
            "max_receive_gap_ms": self._max_gap_ns / 1e6,
            "decode_ms_p50": _percentile(self._decode_ns, 50.0),
            "decode_ms_p95": _percentile(self._decode_ns, 95.0),
            "decode_ms_max": max(self._decode_ns) if self._decode_ns else None,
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
    parser.add_argument("--topic", default=None)
    parser.add_argument("--scan-topic", default=DEFAULT_SCAN_TOPIC)
    parser.add_argument("--min-peak", type=float, default=18.0)
    parser.add_argument("--trace", type=Path, default=None)
    parser.add_argument("--summary", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    subscription = StonefishEchoSubscription(
        topic=args.topic,
        scan_topic=args.scan_topic,
        min_peak=args.min_peak,
        trace_path=args.trace,
        summary_path=args.summary,
    )
    try:
        subscription.spin()
    except KeyboardInterrupt:
        pass
    finally:
        summary = subscription.close()
        print(json.dumps(summary, sort_keys=True), flush=True)
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
