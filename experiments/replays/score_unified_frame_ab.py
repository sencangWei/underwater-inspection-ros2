#!/usr/bin/env python3
"""Score the baseline plus 3 paired default-vs-unified wide A/B runs.

For every run this reads provisional FLU odometry, the canonical stage3_map TF
from /stage3/live_tf, and truth from /bluerov2/odometry.  Raw and map-corrected
positions use one shared first-120 s alignment fitted on the raw trajectory.
Truth is used only for offline scoring.  Unified-run node summaries and pilot
feedback traces are included when present.
"""

from __future__ import annotations

import argparse
import json
import math
import sqlite3
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "src", ROOT, ROOT / "stage3"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation

from local_mapping_odom import source_ns

S_FLIP = np.diag([1.0, -1.0, -1.0])


def _yaw_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _rows(db: sqlite3.Connection, topic: str):
    row = db.execute("select id from topics where name=?", (topic,)).fetchone()
    if row is None:
        return []
    return db.execute(
        "select timestamp, data from messages where topic_id=? order by timestamp",
        (row[0],),
    ).fetchall()


def _interp_quat_pose(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return (
        np.array([float(p.x), float(p.y), float(p.z)]),
        _yaw_quaternion(q.x, q.y, q.z, q.w),
    )


def _score_run(run: Path) -> dict:
    db_path = run / "raw/raw_0.db3"
    events = [json.loads(line) for line in (run / "pilot.jsonl").read_text().splitlines()
              if line.strip()]
    t0 = next(e["source_ns"] for e in events if e["event"] == "task_started")
    t1 = next(e["source_ns"] for e in events if e["event"] in ("task_finished", "run_failed"))
    run_summary = json.loads((run / "summary.json").read_text())
    pilot_losses = sum(1 for e in events if e["event"] == "tracking_loss")
    pilot_resumed = sum(1 for e in events if e["event"] == "tracking_resumed")
    pilot_paused_s = sum(e.get("pause_ns", 0) for e in events
                         if e["event"] == "tracking_resumed") / 1e9

    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        raw_samples = []
        for (_, data) in _rows(db, "/stage3/provisional/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if not (t0 <= tick <= t1):
                continue
            p, yaw = _interp_quat_pose(msg)
            raw_samples.append((tick, p, yaw))
        truth_samples = []
        for (_, data) in _rows(db, "/bluerov2/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if not (t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000):
                continue
            p, yaw = _interp_quat_pose(msg)
            truth_samples.append((tick, p, yaw))
        tf_events = []
        for (_, data) in _rows(db, "/stage3/live_tf"):
            msg = deserialize_message(data, TFMessage)
            for tf in msg.transforms:
                if (tf.header.frame_id, tf.child_frame_id) != ("stage3_map", "stage3_odom"):
                    continue
                stamp = source_ns(tf.header.stamp)
                t = tf.transform.translation
                q = tf.transform.rotation
                rotation = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                translation = np.array([float(t.x), float(t.y), float(t.z)])
                nd = S_FLIP @ rotation @ S_FLIP
                yaw_delta_ned = math.atan2(nd[1, 0], nd[0, 0])
                tf_events.append((stamp, translation, rotation, yaw_delta_ned))
    finally:
        db.close()
    tf_events.sort(key=lambda item: item[0])
    tf_stamps = [item[0] for item in tf_events]

    def tf_at(tick: int):
        index = bisect_left(tf_stamps, tick)
        if index < len(tf_stamps) and tf_stamps[index] == tick:
            return tf_events[index]
        if index == 0:
            return (tick, np.zeros(3), np.eye(3), 0.0)
        return tf_events[index - 1]

    raw_ned = []
    map_ned = []
    ticks = []
    for tick, p_flu, yaw_flu in raw_samples:
        ticks.append(tick)
        p_raw_ned = np.array([p_flu[0], -p_flu[1], -p_flu[2]])
        raw_ned.append((p_raw_ned, -yaw_flu))
        _, translation, rotation, yaw_delta_ned = tf_at(tick)
        p_map_flu = translation + rotation @ p_flu
        p_map_ned = np.array([p_map_flu[0], -p_map_flu[1], -p_map_flu[2]])
        map_ned.append((p_map_ned, -yaw_flu + yaw_delta_ned))
    raw_ned = np.asarray([p for p, _ in raw_ned])
    map_ned = np.asarray([p for p, _ in map_ned])
    raw_yaw = np.asarray([-yaw_flu for _, _, yaw_flu in raw_samples])
    map_yaw = np.asarray([
        -raw_samples[i][2] + tf_at(raw_samples[i][0])[3]
        for i in range(len(raw_samples))
    ])

    truth_ticks = np.array([t for t, _, _ in truth_samples], dtype=float) * 1e-9
    truth_pos = np.array([p for _, p, _ in truth_samples], dtype=float)
    truth_yaw = np.unwrap(np.array([yaw for _, _, yaw in truth_samples], dtype=float))
    times = np.array(ticks, dtype=float) * 1e-9
    truth_xyz = np.column_stack([
        np.interp(times, truth_ticks, truth_pos[:, 0]),
        np.interp(times, truth_ticks, truth_pos[:, 1]),
        np.interp(times, truth_ticks, truth_pos[:, 2]),
    ])
    truth_yaw_t = np.interp(times, truth_ticks, truth_yaw)

    mask = times <= times[0] + 120.0
    if mask.sum() < 3:
        mask = np.ones(len(times), dtype=bool)
    raw_xy_ned = raw_ned[:, :2]
    ca = raw_xy_ned[mask].mean(axis=0)
    cb = truth_xyz[mask, :2].mean(axis=0)
    cov = ((raw_xy_ned[mask] - ca).T @ (truth_xyz[mask, :2] - cb))
    u, _, vt = np.linalg.svd(cov)
    rot = vt.T @ u.T
    if np.linalg.det(rot) < 0:
        vt[-1] *= -1.0
        rot = vt.T @ u.T
    alpha = math.atan2(rot[1, 0], rot[0, 0])

    def metrics(est_pose: np.ndarray, est_yaw: np.ndarray) -> dict:
        aligned_xy = (est_pose[:, :2] - ca) @ rot.T + cb
        xy_err = np.linalg.norm(aligned_xy - truth_xyz[:, :2], axis=1)
        dz = float(np.median(truth_xyz[mask, 2] - est_pose[mask, 2]))
        z_err = np.abs(est_pose[:, 2] + dz - truth_xyz[:, 2])
        yaw_diff = (est_yaw + alpha) - truth_yaw_t
        yaw_err_deg = np.abs(np.rad2deg(np.arctan2(np.sin(yaw_diff), np.cos(yaw_diff))))
        return {
            "xy_rmse_m": round(float(np.sqrt(np.mean(xy_err ** 2))), 4),
            "xy_max_m": round(float(xy_err.max()), 4),
            "xy_end_m": round(float(xy_err[-1]), 4),
            "z_rmse_m": round(float(np.sqrt(np.mean(z_err ** 2))), 4),
            "z_end_m": round(float(z_err[-1]), 4),
            "yaw_rmse_deg": round(float(np.sqrt(np.mean(yaw_err_deg ** 2))), 3),
            "yaw_max_deg": round(float(yaw_err_deg.max()), 3),
            "yaw_end_deg": round(float(yaw_err_deg[-1]), 3),
        }

    result = {
        "run": run.name,
        "completed": bool(run_summary.get("completed")),
        "trial_run_completed": bool(run_summary.get("trial_run_completed", run_summary.get("completed"))),
        "capture_complete": bool(run_summary.get("capture_complete")),
        "tracking_loss_count": int(run_summary.get("tracking_loss_count", pilot_losses)),
        "tracking_recovery_count": int(run_summary.get("tracking_recovery_count", pilot_resumed)),
        "pilot_tracking_loss": pilot_losses,
        "pilot_tracking_resumed": pilot_resumed,
        "pilot_paused_s": round(pilot_paused_s, 2),
        "task_duration_s": round((t1 - t0) / 1e9, 2),
        "raw": metrics(raw_ned, raw_yaw),
        "mapcorr": metrics(map_ned, map_yaw),
    }
    for filename, key in (
        ("unified_map_tf_summary.json", "unified_map_tf"),
        ("echo_pose_graph_summary.json", "echo_pose_graph"),
    ):
        path = run / filename
        if path.is_file():
            result[key] = json.loads(path.read_text())
    feedback_trace = run / "map_feedback.jsonl"
    if feedback_trace.is_file():
        rows = [json.loads(line) for line in feedback_trace.read_text().splitlines()
                if line.strip()]
        changed = [
            r for r in rows
            if math.hypot(r["corrected_pose"][0] - r["raw_pose"][0],
                          r["corrected_pose"][1] - r["raw_pose"][1]) > 1e-6
        ]
        max_delta = max(
            (math.hypot(r["corrected_pose"][0] - r["raw_pose"][0],
                        r["corrected_pose"][1] - r["raw_pose"][1]) for r in rows),
            default=0.0,
        )
        result["feedback"] = {
            "trace_rows": len(rows),
            "changed_rows": len(changed),
            "max_xy_delta_m": round(float(max_delta), 4),
        }
    return result


def _mean_std(values):
    arr = np.asarray(values, dtype=float)
    return {
        "mean": round(float(arr.mean()), 4),
        "std": round(float(arr.std(ddof=1)) if len(arr) > 1 else 0.0, 4),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--summary", type=Path, default=None)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    base = ROOT if not manifest.get("root") else Path(manifest["root"])
    baseline_name = manifest["baseline"]
    baseline = _score_run(base / baseline_name)
    pairs = []
    for item in manifest["pairs"]:
        default_name = item["default"]
        unified_name = item["unified"]
        pairs.append({
            "pair": item.get("pair"),
            "default": _score_run(base / default_name),
            "unified": _score_run(base / unified_name),
        })
    metrics_keys = ("xy_rmse_m", "xy_max_m", "xy_end_m", "z_rmse_m", "z_end_m",
                    "yaw_rmse_deg", "yaw_max_deg", "yaw_end_deg")
    aggregate = {}
    for section in ("raw", "mapcorr"):
        for key in metrics_keys:
            default_vals = [p["default"][section][key] for p in pairs]
            unified_vals = [p["unified"][section][key] for p in pairs]
            diff_vals = [u - d for d, u in zip(default_vals, unified_vals)]
            aggregate[f"{section}.{key}"] = {
                "default": _mean_std(default_vals),
                "unified": _mean_std(unified_vals),
                "paired_diff_unified_minus_default": _mean_std(diff_vals),
            }
    for key in ("tracking_loss_count", "task_duration_s"):
        default_vals = [p["default"][key] for p in pairs]
        unified_vals = [p["unified"][key] for p in pairs]
        diff_vals = [u - d for d, u in zip(default_vals, unified_vals)]
        aggregate[key] = {
            "default": _mean_std(default_vals),
            "unified": _mean_std(unified_vals),
            "paired_diff_unified_minus_default": _mean_std(diff_vals),
        }
    summary = {
        "purpose": "baseline stability run + 3 paired wide-survey default-vs-unified stage3_map A/B runs",
        "baseline": baseline,
        "pairs": pairs,
        "aggregate": aggregate,
    }
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
