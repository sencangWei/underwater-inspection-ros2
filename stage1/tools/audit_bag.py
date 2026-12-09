#!/usr/bin/env python3
"""Read a finalized Humble SQLite rosbag and save stage-1 sensor evidence."""

import argparse
from bisect import bisect_left
from collections import Counter
from contextlib import closing
import json
import math
from pathlib import Path
import re
import sqlite3
import sys

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


NS_PER_S = 1_000_000_000
TOPICS = {
    "left": "/bluerov2/stereo/left/image_color",
    "right": "/bluerov2/stereo/right/image_color",
    "imu": "/bluerov2/imu",
    "msis": "/bluerov2/msis/last_beam",
    "pressure": "/bluerov2/pressure",
    "truth": "/bluerov2/odometry",
}
TYPES = {
    "left": "sensor_msgs/msg/Image",
    "right": "sensor_msgs/msg/Image",
    "imu": "sensor_msgs/msg/Imu",
    "msis": "sensor_msgs/msg/LaserScan",
    "pressure": "sensor_msgs/msg/FluidPressure",
    "truth": "nav_msgs/msg/Odometry",
}


def read_only(db):
    return closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True))


def bag_files(path):
    if path.is_file() and path.suffix == ".db3":
        return [path]
    if path.is_dir():
        found = sorted(path.glob("*.db3"))
        if found:
            return found
    raise ValueError(f"No uncompressed rosbag2 SQLite .db3 files found at {path}")


def clock_stats(stamps):
    if not stamps:
        return {"count": 0, "rate_hz": None}
    delta = np.diff(np.asarray(stamps, dtype=np.int64))
    span = stamps[-1] - stamps[0]
    backwards = int(np.count_nonzero(delta < 0))
    positive = delta[delta > 0]
    return {
        "count": len(stamps),
        "first_ns": stamps[0],
        "last_ns": stamps[-1],
        "duplicates": int(np.count_nonzero(delta == 0)),
        "backwards": backwards,
        "rate_hz": (len(stamps) - 1) * NS_PER_S / span if span > 0 and not backwards else None,
        "max_positive_gap_ms": float(positive.max() / 1_000_000) if positive.size else None,
    }


def stamp_ns(header):
    return header.stamp.sec * NS_PER_S + header.stamp.nanosec


def flat_image(msg):
    """Reshape an 8-bit Image while honoring row padding and its color order."""
    channels = {"mono8": 1, "8UC1": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}
    n = channels.get(msg.encoding)
    if n is None:
        raise ValueError(f"Unsupported Image encoding {msg.encoding!r}")
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    width_bytes = msg.width * n
    if msg.height <= 0 or msg.width <= 0 or msg.step < width_bytes or raw.size != msg.height * msg.step:
        raise ValueError("Image width/height/step and data length do not agree")
    pixels = raw.reshape(msg.height, msg.step)[:, :width_bytes]
    if n == 1:
        return np.ascontiguousarray(pixels)
    pixels = pixels.reshape(msg.height, msg.width, n)
    if msg.encoding in ("bgr8", "bgra8"):
        return np.ascontiguousarray(pixels[:, :, :3])
    return np.ascontiguousarray(pixels[:, :, [2, 1, 0]])


def msis_stats(beams):
    if not beams:
        return None
    angles, one_angle, lo, hi, bin_count, no_echo, invalid, time_increment = zip(*beams)
    raw_angles = np.degrees(np.asarray(angles, dtype=float))
    raw_angles = raw_angles[np.isfinite(raw_angles)]
    # Report both raw min/max and circular coverage, including scans across +/-180.
    rounded = np.unique(np.round(raw_angles % 360, 3) % 360)
    gaps = np.diff(np.r_[rounded, rounded[0] + 360]) if rounded.size else np.array([])
    wrapped_deltas = np.diff(raw_angles)
    crossing = int(np.count_nonzero(np.abs(wrapped_deltas) >= 180))
    wrapped_deltas = (wrapped_deltas + 180) % 360 - 180
    active = wrapped_deltas[np.abs(wrapped_deltas) > 1e-5]
    configured_lo = sorted({x for x in lo if math.isfinite(x)})
    configured_hi = sorted({x for x in hi if math.isfinite(x)})
    return {
        "layout": "one angle per message; ranges contain bin distances, intensities contain range-profile amplitudes",
        "single_angle_messages": sum(one_angle),
        "finite_angle_messages": int(raw_angles.size),
        "reported_raw_angle_min_deg": float(raw_angles.min()) if raw_angles.size else None,
        "reported_raw_angle_max_deg": float(raw_angles.max()) if raw_angles.size else None,
        "distinct_angles_rounded_to_millidegree": int(rounded.size),
        "observed_circular_coverage_deg": float(360 - gaps.max()) if gaps.size else None,
        "largest_unobserved_angular_gap_deg": float(gaps.max()) if gaps.size else None,
        "median_abs_successive_angle_delta_deg": float(np.median(np.abs(active))) if active.size else None,
        "wrap_crossings": crossing,
        "scan_direction_changes": int(np.count_nonzero(active[:-1] * active[1:] < 0)),
        "configured_range_min_m": configured_lo,
        "configured_range_max_m": configured_hi,
        "matched_bin_counts": sorted(set(bin_count)),
        "profiles_with_invalid_or_missing_bins": sum(invalid),
        "all_zero_intensity_profiles": sum(no_echo),
        "reported_time_increment_s": sorted({x for x in time_increment if math.isfinite(x)}),
        "no_echo_note": "all-zero profile is a simulator output proxy, not calibrated probability of detection",
    }


def sensor_detail(role, msg):
    if role == "msis":
        intensity = np.asarray(msg.intensities, dtype=float)
        ranges = np.asarray(msg.ranges, dtype=float)
        invalid = (intensity.size == 0 or intensity.size != ranges.size
                   or not np.all(np.isfinite(intensity)) or not np.all(np.isfinite(ranges)))
        return (
            msg.angle_min, math.isclose(msg.angle_min, msg.angle_max, abs_tol=1e-6),
            msg.range_min, msg.range_max, min(len(msg.ranges), len(msg.intensities)),
            bool(not invalid and not np.any(intensity)), bool(invalid), msg.time_increment,
        )
    if role == "pressure":
        return msg.fluid_pressure
    if role == "truth":
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        return {"position_xyz": [p.x, p.y, p.z], "orientation_xyzw": [q.x, q.y, q.z, q.w]}
    return None


def export_frames(out, choices, origin, rois, truth_rows):
    cv2.setNumThreads(1)
    detector = cv2.ORB_create(nfeatures=1000)
    truth_rows = sorted(truth_rows, key=lambda row: row[0])
    truth_times = [row[0] for row in truth_rows]
    samples = {}
    for (label, role), (_error, record, target, msg) in sorted(choices.items()):
        try:
            pixels = flat_image(msg)
            grey = pixels if pixels.ndim == 2 else cv2.cvtColor(pixels, cv2.COLOR_BGR2GRAY)
            h, w = grey.shape
            features = detector.detect(grey, None)
            regions = {}
            for name, (x, y, width, height) in rois.items():
                if x + width > w or y + height > h:
                    regions[name] = {"error": "ROI is outside image"}
                    continue
                regions[name] = {"rect_xywh": [x, y, width, height], "orb_count": sum(
                    x <= k.pt[0] < x + width and y <= k.pt[1] < y + height for k in features
                )}
            f = out / f"frame_{label}_{role}.png"
            if not cv2.imwrite(str(f), pixels):
                raise ValueError(f"Could not write image to {f}")
            result = {"png": f.name, "width": w, "height": h, "encoding": msg.encoding,
                      "full_image_orb_count": len(features), "rois": regions}
        except (ValueError, cv2.error) as exc:
            result = {"error": str(exc)}
        result.update({
            "requested_bag_relative_s": (target - origin) / NS_PER_S,
            "actual_bag_relative_s": (record - origin) / NS_PER_S,
            "record_minus_requested_ms": (record - target) / 1_000_000,
            "header_stamp_ns": stamp_ns(msg.header),
            "frame_id": msg.header.frame_id,
        })
        if truth_times:
            index = bisect_left(truth_times, record)
            nearby = truth_rows[max(0, index - 1):index + 1]
            t, stamp, frame, pose = min(nearby, key=lambda row: abs(row[0] - record))
            if all(math.isfinite(value) for values in pose.values() for value in values):
                result["nearest_truth_by_record_clock"] = {
                    **pose, "frame_id": frame, "header_stamp_ns": stamp,
                    "truth_minus_camera_record_ms": (t - record) / 1_000_000,
                }
        samples.setdefault(label, {})[role] = result
    for sample in samples.values():
        if "left" in sample and "right" in sample:
            sample["right_minus_left_header_ms"] = (
                sample["right"]["header_stamp_ns"] - sample["left"]["header_stamp_ns"]
            ) / 1_000_000
    return samples


def audit(files, topics, sample_at, rois, expected, out):
    inventory = Counter()
    first, last = None, None
    for db in files:
        with read_only(db) as conn:
            for name, typ, fmt, count in conn.execute(
                "SELECT t.name,t.type,t.serialization_format,count(m.id) FROM topics t "
                "LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id"
            ):
                inventory[(name, typ, fmt)] += count
            low, high = conn.execute("SELECT min(timestamp),max(timestamp) FROM messages").fetchone()
            if low is not None:
                first = low if first is None else min(first, low)
                last = high if last is None else max(last, high)
    if first is None:
        raise ValueError("This bag contains no messages")
    sample_at = sample_at or {"midpoint": (last - first) / (2 * NS_PER_S)}
    targets = {label: first + round(t * NS_PER_S) for label, t in sample_at.items()}
    role_by_name = {name: role for role, name in topics.items()}
    events = {role: [] for role in topics}
    skips = Counter()
    choices = {}
    for db in files:
        with read_only(db) as conn:
            active = {}
            for tid, name, typ, fmt in conn.execute("SELECT id,name,type,serialization_format FROM topics"):
                role = role_by_name.get(name)
                if role is not None and typ == TYPES[role] and fmt == "cdr":
                    active[tid] = (role, get_message(typ))
            if not active:
                continue
            placeholders = ",".join("?" for _ in active)
            records = conn.execute(
                f"SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY timestamp,id",
                tuple(active),
            )
            for tid, received, data in records:
                role, cls = active[tid]
                try:
                    msg = deserialize_message(data, cls)
                except (TypeError, ValueError, RuntimeError):
                    skips[role] += 1
                    continue
                events[role].append((received, stamp_ns(msg.header), msg.header.frame_id, sensor_detail(role, msg)))
                if role in ("left", "right"):
                    for label, target in targets.items():
                        key = (label, role)
                        error = abs(target - received)
                        if key not in choices or error < choices[key][0]:
                            choices[key] = (error, received, target, msg)

    streams = {}
    for role, name in topics.items():
        rows = sorted(events[role], key=lambda event: event[0])
        received = [r[0] for r in rows]
        headers = [r[1] for r in rows]
        report = {
            "topic": name, "expected_type": TYPES[role], "decoded_count": len(rows),
            "deserialization_failures": skips[role],
            "recorded_types_and_formats": [
                {"type": typ, "format": fmt, "count": count}
                for (topic, typ, fmt), count in sorted(inventory.items()) if name == topic
            ],
            "bag_record_clock": clock_stats(received), "header_clock": clock_stats(headers),
            "zero_header_stamp_count": headers.count(0),
            "frame_ids": dict(Counter(r[2] for r in rows)),
        }
        if role in expected:
            measured = report["bag_record_clock"]["rate_hz"]
            nominal = expected[role]
            error = abs(measured / nominal - 1) if measured is not None else None
            report["rate_check"] = {"nominal_hz": nominal, "relative_error": error,
                                    "pass_within_10_percent": error is not None and error <= .10}
        if role == "msis":
            report["beam_profile"] = msis_stats([r[3] for r in rows])
        if role == "pressure":
            values = [r[3] for r in rows if math.isfinite(r[3])]
            report["pressure_pa"] = {"min": min(values), "max": max(values),
                                     "median": float(np.median(values))} if values else None
        streams[role] = report
    gps = [
        {"topic": topic, "type": typ, "count": count}
        for (topic, typ, _), count in sorted(inventory.items())
        if typ.endswith("/NavSatFix") or "gps" in topic.lower().split("/")
    ]
    samples = export_frames(out, choices, first, rois, events["truth"])
    missing = [role for role in TOPICS if role != "truth" and not streams[role]["decoded_count"]]
    return {
        "databases": [str(p) for p in files], "bag_record_duration_s": (last - first) / NS_PER_S,
        "recorded_topics": [
            {"topic": topic, "type": typ, "format": fmt, "count": count}
            for (topic, typ, fmt), count in sorted(inventory.items())
        ],
        "streams": streams, "missing_required_roles": missing, "gps_entries": gps,
        "gps_absent_from_recording": not gps, "camera_samples": samples,
        "claims": {
            "bag_record_clock": "SQLite recording timestamp; clock source is chosen by the recorder, not assumed to be wall time",
            "header_clock": "message header stamps, not independently verified acquisition time",
            "publishers": "rosbag SQLite does not preserve per-message publisher identity; check ros2 topic info -v live",
            "camera_features": "ORB nfeatures=1000; image/ROI texture count only, not a proof of visibility at 2 m",
            "truth": "evaluation only, not a SVIn2 input",
        },
    }


def assign_many(values, kind, convert, allowed=None):
    result = {}
    for raw in values:
        key, eq, value = raw.partition("=")
        if not eq or not value or not re.fullmatch(r"[A-Za-z0-9_-]+", key):
            raise ValueError(f"{kind} must be LABEL=VALUE: {raw!r}")
        if key in result or (allowed is not None and key not in allowed):
            raise ValueError(f"Duplicate or unknown {kind} label: {key}")
        result[key] = convert(value)
    return result


def nonnegative(text):
    value = float(text)
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"Expected a finite nonnegative number: {text!r}")
    return value


def positive(text):
    value = nonnegative(text)
    if value == 0:
        raise ValueError("Expected Hz must be positive")
    return value


def rectangle(text):
    coords = tuple(map(int, text.split(",")))
    if len(coords) != 4 or min(coords) < 0 or min(coords[2:]) == 0:
        raise ValueError("ROI must be x,y,width,height with positive width/height")
    return coords


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="uncompressed rosbag2 SQLite directory or individual .db3")
    parser.add_argument("--out-dir", type=Path, required=True, help="new directory for audit.json and PNGs")
    parser.add_argument("--topic", action="append", default=[], metavar="ROLE=TOPIC")
    parser.add_argument("--expected-hz", action="append", default=[], metavar="ROLE=HZ")
    parser.add_argument("--sample-at", action="append", default=[], metavar="LABEL=SECONDS")
    parser.add_argument("--roi", action="append", default=[], metavar="LABEL=X,Y,W,H")
    parser.add_argument("--require-pass", action="store_true",
                        help="fail for missing required streams, recorded GPS, decode failures, or failed declared rates")
    args = parser.parse_args(argv)
    try:
        topics = {**TOPICS, **assign_many(args.topic, "topic", str, TOPICS)}
        if any(not name.startswith("/") for name in topics.values()) or len(set(topics.values())) != len(topics):
            raise ValueError("Topic names must be distinct, absolute ROS names")
        samples = assign_many(args.sample_at, "sample", nonnegative)
        rois = assign_many(args.roi, "ROI", rectangle)
        expected = assign_many(args.expected_hz, "rate", positive, TOPICS)
        files = bag_files(args.bag)
        args.out_dir.mkdir(parents=True)
        report = audit(files, topics, samples, rois, expected, args.out_dir)
        result = args.out_dir / "audit.json"
        result.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        print(result)
    except (ValueError, OSError, sqlite3.Error) as exc:
        parser.exit(2, f"audit_bag: {exc}\n")
    streams = report["streams"].values()
    passed = (
        not report["missing_required_roles"]
        and report["gps_absent_from_recording"]
        and all(not stream["deserialization_failures"]
                and stream.get("rate_check", {}).get("pass_within_10_percent", True)
                for stream in streams)
    )
    return 0 if passed or not args.require_pass else 1


if __name__ == "__main__":
    sys.exit(main())
