#!/usr/bin/env python3
"""Golden replay: new Echo adapter/contract vs legacy Stonefish Echo decoder.

Reads a recorded B0 raw bag directly (no live simulator), decodes every Echo
image with both implementations, and compares:
  - valid-beam mask and ranges;
  - body-frame beam directions;
  - legacy SonarError (range, heading) measurements from the compatibility layer.
"""

from __future__ import annotations

import argparse
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "src", ROOT, ROOT / "stage3"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from scipy.spatial.transform import Rotation

from b0.adapters.sim_stonefish import decode_echo_message, echo_body_directions, echo_profile
from b0.localization.compat import to_legacy_echo_measurements
from stage3 import sonar_hardware
from stage3.live_opti_acoustic_cloud import fan_directions, fls_peaks


def read_echo_messages(db_path: Path, topic: str):
    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        row = db.execute("select id from topics where name=?", (topic,)).fetchone()
        if row is None:
            raise ValueError(f"topic not found in bag: {topic}")
        topic_id = row[0]
        cursor = db.execute(
            "select data from messages where topic_id=? order by timestamp", (topic_id,))
        for (data,) in cursor:
            yield deserialize_message(data, Image)
    finally:
        db.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--bag",
        type=Path,
        default=ROOT / "evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01/raw",
    )
    parser.add_argument("--summary", type=Path, default=None)
    args = parser.parse_args()

    bag_dir = args.bag
    db_path = bag_dir / "raw_0.db3" if bag_dir.is_dir() else bag_dir
    if not db_path.is_file():
        raise SystemExit(f"missing bag database: {db_path}")

    profile = echo_profile()
    spec = sonar_hardware.layout_for("echo_omniscan3d").fls
    legacy_directions = fan_directions(spec.beams, spec.horizontal_fov)
    _, mount_rotation = sonar_hardware.mount(spec)
    new_directions = echo_body_directions(profile)

    frames = 0
    total_valid = 0
    max_dir_diff = 0.0
    max_range_diff = 0.0
    mask_mismatch = 0
    measurement_count_mismatch = 0
    max_measurement_range_diff = 0.0
    max_measurement_heading_diff = 0.0
    total_legacy_measurements = 0

    for msg in read_echo_messages(db_path, spec.topic):
        scan = decode_echo_message(msg, profile=profile)
        points, strength = fls_peaks(msg, spec, legacy_directions)
        legacy_ranges = np.linalg.norm(points, axis=1)
        legacy_mask = strength >= 18.0
        if not np.array_equal(scan.valid_mask, legacy_mask):
            mask_mismatch += int((scan.valid_mask ^ legacy_mask).sum())
        valid = legacy_mask
        if valid.any():
            legacy_vectors = mount_rotation.apply(points[valid])
            legacy_unit = legacy_vectors / legacy_ranges[valid, None]
            new_unit = np.column_stack((
                np.cos(scan.elevation_rad[valid]) * np.cos(scan.azimuth_rad[valid]),
                np.cos(scan.elevation_rad[valid]) * np.sin(scan.azimuth_rad[valid]),
                np.sin(scan.elevation_rad[valid]),
            ))
            max_dir_diff = max(max_dir_diff, float(np.max(np.abs(new_unit - legacy_unit))))
            max_range_diff = max(
                max_range_diff,
                float(np.max(np.abs(scan.ranges_m[valid] - legacy_ranges[valid]))),
            )
            total_valid += int(valid.sum())

        legacy_measurements = []
        for beam_index in range(0, spec.beams, 8):
            if strength[beam_index] < 18.0:
                continue
            range_m = float(legacy_ranges[beam_index])
            if range_m > 12.0:
                continue
            direction = mount_rotation.apply(points[beam_index])
            heading = float(np.arctan2(direction[1], direction[0]))
            legacy_measurements.append((beam_index, range_m, heading))
        new_measurements = to_legacy_echo_measurements(scan)
        if len(legacy_measurements) != len(new_measurements):
            measurement_count_mismatch += 1
        else:
            for old, new in zip(legacy_measurements, new_measurements):
                max_measurement_range_diff = max(
                    max_measurement_range_diff, abs(old[1] - new.range_m))
                max_measurement_heading_diff = max(
                    max_measurement_heading_diff, abs(old[2] - new.heading_rad))
        total_legacy_measurements += len(legacy_measurements)
        frames += 1
        if frames % 500 == 0:
            print(f"processed {frames} frames", flush=True)

    summary = {
        "bag": str(db_path),
        "topic": spec.topic,
        "frames": frames,
        "total_valid_beams": total_valid,
        "max_direction_diff": max_dir_diff,
        "max_range_diff_m": max_range_diff,
        "valid_mask_mismatches": mask_mismatch,
        "measurement_count_mismatches": measurement_count_mismatch,
        "total_legacy_measurements": total_legacy_measurements,
        "max_measurement_range_diff_m": max_measurement_range_diff,
        "max_measurement_heading_diff_rad": max_measurement_heading_diff,
    }
    summary["passed"] = (
        frames > 0
        and max_dir_diff < 1e-9
        and max_range_diff < 1e-9
        and mask_mismatch == 0
        and measurement_count_mismatch == 0
        and max_measurement_range_diff < 1e-9
        and max_measurement_heading_diff < 1e-9
    )
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
