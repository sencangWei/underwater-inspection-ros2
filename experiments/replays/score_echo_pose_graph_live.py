#!/usr/bin/env python3
"""Score the live Echo pose-graph map->odom correction from a recorded B0 run.

Reads ``/stage3/provisional/odometry``, truth ``/bluerov2/odometry`` and the
isolated ``/stage3/echo_pose_graph/map_to_odom`` TF topic from the raw bag.
Truth is used only for offline scoring.  The same alignment transform fitted
on the raw trajectory's first 120 s is applied to both raw and corrected
trajectories.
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

from b0.localization.echo_pose_graph import compose_pose, invert_pose, wrap_angle
from local_mapping_odom import source_ns

ODOM_FRAME = "stage3_odom"


def _read_rows(db: sqlite3.Connection, topic: str):
    row = db.execute("select id from topics where name=?", (topic,)).fetchone()
    if row is None:
        return []
    return db.execute(
        "select data from messages where topic_id=? order by timestamp", (row[0],),
    ).fetchall()


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _evaluate(poses: np.ndarray, times: np.ndarray, truth_ticks: np.ndarray,
              truth_xy: np.ndarray, truth_yaw: np.ndarray, alignment=None):
    estimate_xy = np.column_stack((poses[:, 0], -poses[:, 1]))
    truth_interp_xy = np.column_stack((
        np.interp(times, truth_ticks, truth_xy[:, 0]),
        np.interp(times, truth_ticks, truth_xy[:, 1]),
    ))
    truth_interp_yaw = np.interp(times, truth_ticks, truth_yaw)
    if alignment is None:
        mask = times <= times[0] + 120.0
        if mask.sum() < 3:
            mask = np.ones(len(times), dtype=bool)
        source_center = estimate_xy[mask].mean(axis=0)
        target_center = truth_interp_xy[mask].mean(axis=0)
        covariance = ((estimate_xy[mask] - source_center).T
                      @ (truth_interp_xy[mask] - target_center))
        u, _, vt = np.linalg.svd(covariance)
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0:
            vt[-1] *= -1.0
            rotation = vt.T @ u.T
        alpha = math.atan2(rotation[1, 0], rotation[0, 0])
        alignment = (source_center, target_center, rotation, alpha)
    else:
        source_center, target_center, rotation, alpha = alignment
    aligned_xy = (estimate_xy - source_center) @ rotation.T + target_center
    position_error = np.linalg.norm(aligned_xy - truth_interp_xy, axis=1)
    yaw_error = np.abs(np.rad2deg(np.arctan2(
        np.sin((-poses[:, 2] + alpha) - truth_interp_yaw),
        np.cos((-poses[:, 2] + alpha) - truth_interp_yaw),
    )))
    return {
        "n": int(len(poses)),
        "xy_rmse_cm": round(float(np.sqrt(np.mean(position_error ** 2)) * 100.0), 3),
        "xy_max_cm": round(float(position_error.max() * 100.0), 3),
        "xy_end_cm": round(float(position_error[-1] * 100.0), 3),
        "yaw_rmse_deg": round(float(np.sqrt(np.mean(yaw_error ** 2))), 3),
        "yaw_max_deg": round(float(yaw_error.max()), 3),
        "yaw_end_deg": round(float(yaw_error[-1]), 3),
    }, alignment


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--summary", type=Path, default=None)
    parser.add_argument("--tf-topic", default="/stage3/live_tf")
    parser.add_argument("--map-frame", default="stage3_map")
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
        for (data,) in _read_rows(db, "/stage3/provisional/odometry"):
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
        for (data,) in _read_rows(db, "/bluerov2/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if not (t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000):
                continue
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            truth.append((
                tick,
                float(p.x), float(p.y),
                _yaw_from_quaternion(q.x, q.y, q.z, q.w),
            ))
        corrections = []
        for (data,) in _read_rows(db, args.tf_topic):
            msg = deserialize_message(data, TFMessage)
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) != (args.map_frame, ODOM_FRAME):
                    continue
                tick = source_ns(tf.header.stamp)
                t = tf.transform.translation
                q = tf.transform.rotation
                corrections.append((
                    tick,
                    np.array([float(t.x), float(t.y),
                              _yaw_from_quaternion(q.x, q.y, q.z, q.w)]),
                ))
    finally:
        db.close()

    raw_times = np.array([t for t, _ in raw_samples], dtype=float) * 1e-9
    raw_poses = np.array([p for _, p in raw_samples], dtype=float)
    truth_ticks = np.array([t for t, *_ in truth], dtype=float) * 1e-9
    truth_values = np.array([[x, y, yaw] for _, x, y, yaw in truth], dtype=float)
    truth_yaw = np.unwrap(truth_values[:, 2])

    correction_times = []
    correction_poses = []
    for tick, pose in sorted(corrections, key=lambda item: item[0]):
        correction_times.append(tick)
        correction_poses.append(pose)
    corrected_poses = []
    current = np.zeros(3, dtype=float)
    index = 0
    for tick, pose in zip([t for t, _ in raw_samples], raw_poses):
        while index < len(correction_times) and correction_times[index] <= tick:
            current = correction_poses[index]
            index += 1
        corrected_poses.append(compose_pose(current, pose))
    corrected_poses = np.asarray(corrected_poses, dtype=float)

    raw_metrics, alignment = _evaluate(
        raw_poses, raw_times, truth_ticks, truth_values[:, :2], truth_yaw)
    corrected_metrics, _ = _evaluate(
        corrected_poses, raw_times, truth_ticks, truth_values[:, :2], truth_yaw,
        alignment=alignment)

    trace_path = run / "echo_pose_graph.jsonl"
    trace_lines = []
    if trace_path.is_file():
        trace_lines = [json.loads(line) for line in trace_path.read_text().splitlines()
                       if line.strip()]
    node_summary_path = run / "echo_pose_graph_summary.json"
    node_summary = (json.loads(node_summary_path.read_text())
                    if node_summary_path.is_file() else None)
    run_summary_path = run / "summary.json"
    run_summary = (json.loads(run_summary_path.read_text())
                   if run_summary_path.is_file() else None)

    summary = {
        "run": str(run),
        "correction_tf_topic": args.tf_topic,
        "map_frame": args.map_frame,
        "run_completed": None if run_summary is None else run_summary.get("completed"),
        "raw_odom_samples": len(raw_samples),
        "truth_samples": len(truth),
        "correction_tf_messages": len(corrections),
        "correction_trace_lines": len(trace_lines),
        "node_summary": node_summary,
        "metrics": {
            "raw_odometry": raw_metrics,
            "map_corrected": corrected_metrics,
        },
        "correction": {
            "first_stamp_ns": correction_times[0] if correction_times else None,
            "last_stamp_ns": correction_times[-1] if correction_times else None,
            "last_corrected_pose_flu": ([round(float(v), 6) for v in corrected_poses[-1]]
                                        if len(corrected_poses) else None),
            "last_map_to_odom_pose": ([round(float(v), 6) for v in correction_poses[-1]]
                                      if correction_poses else None),
        },
    }
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
