#!/usr/bin/env python3
"""Replay the unified stage3_map TF fusion from a recorded B0 raw bag.

Reads RTAB and Echo map->odom corrections plus admitted odometry from the bag,
runs the latest pure fusion policy (including the RTAB step gate and Echo
freshness/identity gating), and scores raw vs RTAB vs Echo vs unified poses
against truth with one shared first-120 s alignment.
"""

from __future__ import annotations

import argparse
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "src", ROOT, ROOT / "stage3"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage

from b0.localization.echo_pose_graph import compose_pose, wrap_angle
from b0.localization.map_frame_fusion import MapFusionConfig, fuse_map_to_odom
from local_mapping_odom import source_ns
from score_echo_pose_graph_live import _evaluate, _yaw_from_quaternion

MAP_FRAME = "stage3_map"
ODOM_FRAME = "stage3_odom"
MAX_ECHO_AGE_S = 1.5


def _rows(db: sqlite3.Connection, topic: str):
    row = db.execute("select id from topics where name=?", (topic,)).fetchone()
    if row is None:
        return []
    return db.execute(
        "select timestamp, data from messages where topic_id=? order by timestamp",
        (row[0],),
    ).fetchall()


def _tf_events(db: sqlite3.Connection, topic: str, map_frame: str):
    events = []
    for bag_ns, data in _rows(db, topic):
        msg = deserialize_message(data, TFMessage)
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != (map_frame, ODOM_FRAME):
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            stamp_ns = source_ns(tf.header.stamp)
            yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)
            events.append((
                int(bag_ns), stamp_ns,
                np.array([float(t.x), float(t.y), float(t.z)]),
                np.array([float(q.x), float(q.y), float(q.z), float(q.w)]),
                np.array([float(t.x), float(t.y), yaw]),
            ))
    return events


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--summary", type=Path, default=None)
    args = parser.parse_args()
    run = args.run
    db_path = run / "raw/raw_0.db3"
    if not db_path.is_file():
        raise SystemExit(f"missing raw bag: {db_path}")
    events = [json.loads(line) for line in (run / "pilot.jsonl").read_text().splitlines()
              if line.strip()]
    t0 = next(e["source_ns"] for e in events if e["event"] == "task_started")
    t1 = next(e["source_ns"] for e in events if e["event"] in ("task_finished", "run_failed"))

    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        raw_samples = []
        for (_, data) in _rows(db, "/stage3/provisional/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if not (t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000):
                continue
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            raw_samples.append((
                tick,
                np.array([float(p.x), float(p.y),
                          _yaw_from_quaternion(q.x, q.y, q.z, q.w)]),
            ))
        truth = []
        for (_, data) in _rows(db, "/bluerov2/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if not (t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000):
                continue
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            truth.append((tick, float(p.x), float(p.y),
                          _yaw_from_quaternion(q.x, q.y, q.z, q.w)))
        rtab_events = _tf_events(db, "/stage3/rtab_tf", MAP_FRAME)
        echo_events = _tf_events(db, "/stage3/echo_pose_graph/map_to_odom", MAP_FRAME)
        live_events = _tf_events(db, "/stage3/live_tf", MAP_FRAME)
    finally:
        db.close()

    if not rtab_events or not raw_samples or not truth:
        raise SystemExit("missing rtab TF, provisional odometry, or truth in bag")

    config = MapFusionConfig()
    # Simulate the adapter: RTAB step gate, Echo freshness/identity gating.
    echo_events_sorted = sorted(echo_events, key=lambda e: e[0])
    echo_index = 0
    latest_echo = None
    echo_has_correction = False
    last_accepted_rtab = None
    accepted_rtab = None
    step_outputs = []  # (output_stamp_ns, pose_se2)
    simulated_counts = {}

    def emit(timestamp_ns, pose, source):
        simulated_counts[source] = simulated_counts.get(source, 0) + 1
        step_outputs.append((int(timestamp_ns), np.asarray(pose, dtype=float)))

    for bag_ns, stamp_ns, translation, quat, rtab_pose in sorted(rtab_events, key=lambda e: e[0]):
        while echo_index < len(echo_events_sorted) and echo_events_sorted[echo_index][0] <= bag_ns:
            echo_bag, echo_stamp, _, _, echo_pose = echo_events_sorted[echo_index]
            latest_echo = (echo_bag, echo_pose)
            if np.linalg.norm(echo_pose[:2]) > 1e-6 or abs(echo_pose[2]) > 1e-6:
                echo_has_correction = True
            echo_index += 1
        step_rejected = False
        if last_accepted_rtab is not None:
            step_t = float(np.linalg.norm(rtab_pose[:2] - last_accepted_rtab[:2]))
            step_y = float(abs(wrap_angle(float(rtab_pose[2] - last_accepted_rtab[2]))))
            if (step_t > config.max_source_step_translation_m
                    or step_y > config.max_source_step_rotation_rad):
                step_rejected = True
                simulated_counts["rtab_step_rejected"] = simulated_counts.get(
                    "rtab_step_rejected", 0) + 1
        if not step_rejected:
            last_accepted_rtab = rtab_pose
            accepted_rtab = rtab_pose
        if accepted_rtab is None:
            continue
        echo_pose = None
        if echo_has_correction and latest_echo is not None:
            echo_bag, candidate = latest_echo
            if (bag_ns - echo_bag) * 1e-9 <= MAX_ECHO_AGE_S:
                echo_pose = candidate
        try:
            result = fuse_map_to_odom(accepted_rtab, echo_pose, config)
        except ValueError:
            simulated_counts["source_gate_rejected"] = simulated_counts.get(
                "source_gate_rejected", 0) + 1
            emit(stamp_ns, accepted_rtab, "held_after_gate")
            continue
        emit(stamp_ns, result.pose, result.source)

    # Convert step_outputs to an asof table keyed by output stamp.
    step_outputs.sort(key=lambda item: item[0])

    def correction_asof(outputs, tick):
        lo, hi = 0, len(outputs)
        while lo < hi:
            mid = (lo + hi) // 2
            if outputs[mid][0] <= tick:
                lo = mid + 1
            else:
                hi = mid
        if lo == 0:
            return np.zeros(3, dtype=float)
        return outputs[lo - 1][1]

    raw_times = np.array([t for t, _ in raw_samples], dtype=float) * 1e-9
    raw_poses = np.array([p for _, p in raw_samples], dtype=float)
    truth_ticks = np.array([t for t, *_ in truth], dtype=float) * 1e-9
    truth_xy = np.array([[x, y] for _, x, y, _ in truth], dtype=float)
    truth_yaw = np.unwrap(np.array([yaw for *_, yaw in truth], dtype=float))

    rtab_timeline = [(stamp, pose) for _, stamp, _, _, pose in sorted(rtab_events, key=lambda e: e[1])]
    echo_timeline = [(stamp, pose) for _, stamp, _, _, pose in sorted(echo_events, key=lambda e: e[1])]
    live_timeline = [(stamp, pose) for _, stamp, _, _, pose in sorted(live_events, key=lambda e: e[1])]

    def corrected_with(timeline):
        return np.asarray([
            compose_pose(correction_asof(timeline, tick), pose)
            for tick, pose in zip([t for t, _ in raw_samples], raw_poses)
        ], dtype=float)

    raw_metrics, alignment = _evaluate(
        raw_poses, raw_times, truth_ticks, truth_xy, truth_yaw)
    metric_sets = {"raw_odometry": raw_metrics}
    for label, timeline in (
        ("rtab_only", rtab_timeline),
        ("echo_only", echo_timeline),
        ("live_unified", live_timeline),
        ("simulated_unified_latest", step_outputs),
    ):
        if not timeline:
            continue
        metrics, _ = _evaluate(
            corrected_with(timeline), raw_times, truth_ticks, truth_xy, truth_yaw,
            alignment=alignment)
        metric_sets[label] = metrics

    summary = {
        "run": str(run),
        "config": {
            "echo_weight": config.echo_weight,
            "max_discrepancy_translation_m": config.max_discrepancy_translation_m,
            "max_discrepancy_rotation_rad": config.max_discrepancy_rotation_rad,
            "max_source_translation_m": config.max_source_translation_m,
            "max_source_rotation_rad": config.max_source_rotation_rad,
            "max_source_step_translation_m": config.max_source_step_translation_m,
            "max_source_step_rotation_rad": config.max_source_step_rotation_rad,
            "max_echo_age_s": MAX_ECHO_AGE_S,
        },
        "raw_odom_samples": len(raw_samples),
        "rtab_events": len(rtab_events),
        "echo_events": len(echo_events),
        "live_unified_events": len(live_events),
        "simulated_counts": simulated_counts,
        "metrics": metric_sets,
    }
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
