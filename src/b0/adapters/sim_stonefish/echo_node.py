"""ROS 2 subscription adapter for the Stonefish Echo image stream."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Callable

from b0.contracts import SonarScan
from b0.localization.compat import to_legacy_echo_measurements

from .echo_adapter import decode_echo_message, echo_profile


class StonefishEchoSubscription:
    """Subscribe to Stonefish Echo images and emit canonical ``SonarScan``.

    The class owns only subscription/decoding glue.  ``on_scan`` is the hook
    for the localization compatibility/core layer; without it, frames are
    counted and optionally traced as JSON lines for golden replay checks.
    """

    def __init__(
        self,
        *,
        node_name: str = "b0_echo_adapter",
        topic: str | None = None,
        min_peak: float = 18.0,
        trace_path: Path | None = None,
        on_scan: Callable[[SonarScan], None] | None = None,
    ) -> None:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self._rclpy = rclpy
        self.profile = echo_profile()
        self.topic = self.profile.topic if topic is None else topic
        self.min_peak = float(min_peak)
        self.on_scan = on_scan
        self.frame_count = 0
        self.valid_beams = 0
        self.compat_measurements = 0
        self._trace_file = None
        if trace_path is not None:
            trace_path = Path(trace_path)
            trace_path.parent.mkdir(parents=True, exist_ok=True)
            self._trace_file = trace_path.open("w", encoding="utf-8")
        self.node = Node(node_name)
        self._image_type = Image
        self._subscription = self.node.create_subscription(
            Image, self.topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg) -> None:
        scan = decode_echo_message(msg, profile=self.profile, min_peak=self.min_peak)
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
        return {
            "topic": self.topic,
            "frames": self.frame_count,
            "valid_beams": self.valid_beams,
            "compat_measurements": self.compat_measurements,
        }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default=None)
    parser.add_argument("--min-peak", type=float, default=18.0)
    parser.add_argument("--trace", type=Path, default=None)
    args, ros_args = parser.parse_known_args(argv)

    import rclpy

    rclpy.init(args=ros_args or None)
    subscription = StonefishEchoSubscription(
        topic=args.topic,
        min_peak=args.min_peak,
        trace_path=args.trace,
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
