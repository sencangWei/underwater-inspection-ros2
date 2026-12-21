#!/usr/bin/env python3
"""Replay a recorded B0 run through the offline Echo pose-graph prototype.

This is an experiment/validation script, not production localization.  Truth
from ``/bluerov2/odometry`` is read only for offline scoring and diagnostics;
the estimator itself uses the decoded Echo scan, the provisional odometry, and
the core ``b0.localization.echo_pose_graph`` module.
"""

from __future__ import annotations

import argparse
import json
import math
import sqlite3
import sys
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "src", ROOT, ROOT / "stage3"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image

from b0.adapters.sim_stonefish import decode_echo_message, echo_profile
from b0.localization.echo_pose_graph import (
    EchoPoseGraphConfig,
    EchoPoseGraphOnline,
    EchoScanSample,
    build_keyframes,
    compose_pose,
    correction_within_gate,
    echo_scan_to_xy_points,
    find_loop_closures,
    invert_pose,
    optimize_pose_graph,
    wrap_angle,
)
from live_opti_acoustic_cloud import pose_at, pose_values
from local_mapping_odom import source_ns


def _read_topic_rows(db: sqlite3.Connection, topic: str):
    row = db.execute("select id from topics where name=?", (topic,)).fetchone()
    if row is None:
        raise ValueError(f"topic not found in bag: {topic}")
    return db.execute(
        "select data from messages where topic_id=? order by timestamp", (row[0],),
    ).fetchall()


def _stats_summary(values_cm: list[float], values_deg: list[float]) -> dict:
    if not values_cm:
        return {
            "xy_median_cm": None,
            "xy_p90_cm": None,
            "yaw_median_deg": None,
            "yaw_p90_deg": None,
        }
    return {
        "xy_median_cm": round(float(np.median(values_cm)), 3),
        "xy_p90_cm": round(float(np.percentile(values_cm, 90)), 3),
        "yaw_median_deg": round(float(np.median(values_deg)), 4),
        "yaw_p90_deg": round(float(np.percentile(values_deg, 90)), 4),
    }


def _evaluate_pose(
    keyframes,
    poses: np.ndarray,
    truth_ticks_s: np.ndarray,
    truth_values: np.ndarray,
    truth_yaw_unwrapped: np.ndarray,
    alignment_window_s: float,
    alignment=None,
):
    times = np.array([kf.stamp_ns for kf in keyframes], dtype=float) * 1e-9
    tx = np.interp(times, truth_ticks_s, truth_values[:, 0])
    ty = np.interp(times, truth_ticks_s, truth_values[:, 1])
    truth_xy = np.column_stack((tx, ty))
    truth_yaw = np.interp(times, truth_ticks_s, truth_yaw_unwrapped)
    estimate_xy = np.column_stack((poses[:, 0], -poses[:, 1]))
    if alignment is None:
        mask = times <= times[0] + alignment_window_s
        if mask.sum() < 3:
            mask = np.ones(len(times), dtype=bool)
        source_center = estimate_xy[mask].mean(axis=0)
        target_center = truth_xy[mask].mean(axis=0)
        covariance = ((estimate_xy[mask] - source_center).T
                      @ (truth_xy[mask] - target_center))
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
    position_error = np.linalg.norm(aligned_xy - truth_xy, axis=1)
    estimate_yaw_ned = -poses[:, 2] + alpha
    yaw_diff = estimate_yaw_ned - truth_yaw
    yaw_error = np.abs(np.rad2deg(np.arctan2(np.sin(yaw_diff), np.cos(yaw_diff))))
    metrics = {
        "n": int(len(keyframes)),
        "xy_rmse_cm": round(float(np.sqrt(np.mean(position_error ** 2)) * 100.0), 3),
        "xy_max_cm": round(float(position_error.max() * 100.0), 3),
        "xy_end_cm": round(float(position_error[-1] * 100.0), 3),
        "yaw_rmse_deg": round(float(np.sqrt(np.mean(yaw_error ** 2))), 3),
        "yaw_max_deg": round(float(yaw_error.max()), 3),
        "yaw_end_deg": round(float(yaw_error[-1]), 3),
    }
    return metrics, alignment


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--run",
        type=Path,
        default=ROOT / "evidence/phase3/B0_live_opti_echo_omniscan3d_underbody_01",
    )
    parser.add_argument("--summary", type=Path, default=None)
    parser.add_argument("--alignment-window-s", type=float, default=120.0)
    args = parser.parse_args()

    run = args.run
    db_path = run / "raw/raw_0.db3"
    pilot_path = run / "pilot.jsonl"
    if not db_path.is_file():
        raise SystemExit(f"missing raw bag: {db_path}")
    if not pilot_path.is_file():
        raise SystemExit(f"missing pilot log: {pilot_path}")

    events = [json.loads(line) for line in pilot_path.read_text().splitlines() if line.strip()]
    t0 = next(e["source_ns"] for e in events if e["event"] == "task_started")
    t1 = next(e["source_ns"] for e in events if e["event"] in ("task_finished", "run_failed"))

    config = EchoPoseGraphConfig()
    profile = echo_profile()
    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        odom_poses: dict[int, np.ndarray] = {}
        for (data,) in _read_topic_rows(db, "/stage3/provisional/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000:
                odom_poses[tick] = pose_values(
                    msg.pose.pose.position, msg.pose.pose.orientation)

        truth: dict[int, list[float]] = {}
        for (data,) in _read_topic_rows(db, "/bluerov2/odometry"):
            msg = deserialize_message(data, Odometry)
            tick = source_ns(msg.header.stamp)
            if t0 - 1_000_000_000 <= tick <= t1 + 1_000_000_000:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw_ned = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                truth[tick] = [float(p.x), float(p.y), float(p.z), float(yaw_ned)]

        samples: list[EchoScanSample] = []
        for (data,) in _read_topic_rows(db, profile.topic):
            msg = deserialize_message(data, Image)
            tick = source_ns(msg.header.stamp)
            if not (t0 <= tick <= t1):
                continue
            pose_result = pose_at(odom_poses, tick)
            if pose_result is None:
                continue
            position, orientation, _ = pose_result
            try:
                scan = decode_echo_message(msg, profile=profile)
            except Exception:
                continue
            points = echo_scan_to_xy_points(scan, config)
            if len(points) < config.min_sample_points:
                continue
            yaw = float(orientation.as_euler("xyz")[2])
            samples.append(EchoScanSample(
                stamp_ns=int(tick),
                raw_pose=np.array([position[0], position[1], yaw], dtype=float),
                points_xy_m=points,
            ))
    finally:
        db.close()

    keyframes = build_keyframes(samples, config)
    if len(keyframes) < 2:
        raise SystemExit(f"not enough keyframes: {len(keyframes)}")
    raw_poses = np.array([kf.raw_pose for kf in keyframes], dtype=float)
    loop_result = find_loop_closures(keyframes, raw_poses, config)
    optimized_poses = optimize_pose_graph(raw_poses, loop_result.closures, config)

    truth_ticks = np.array(sorted(truth), dtype=float) * 1e-9
    truth_values = np.array([truth[t] for t in sorted(truth)], dtype=float)
    truth_yaw_unwrapped = np.unwrap(truth_values[:, 3])

    raw_metrics, raw_alignment = _evaluate_pose(
        keyframes, raw_poses, truth_ticks, truth_values, truth_yaw_unwrapped,
        args.alignment_window_s)
    opt_metrics, _ = _evaluate_pose(
        keyframes, optimized_poses, truth_ticks, truth_values, truth_yaw_unwrapped,
        args.alignment_window_s, alignment=raw_alignment)

    # Simulate the causal online tracker in the same scan order as live input.
    online_tracker = EchoPoseGraphOnline(config)
    online_poses = []
    online_step_ms = []
    latest_safe_correction = np.zeros(3, dtype=float)
    gate_rejections = 0
    correction_updates = 0
    first_closure_keyframe = None
    max_correction_translation_m = 0.0
    max_correction_rotation_deg = 0.0
    for sample in samples:
        started = time.perf_counter()
        update = online_tracker.add_scan(
            sample.stamp_ns, sample.raw_pose, sample.points_xy_m)
        online_step_ms.append((time.perf_counter() - started) * 1000.0)
        if update.keyframe_index is None or update.correction is None:
            continue
        correction = np.asarray(update.correction.pose, dtype=float)
        if correction_within_gate(correction, config):
            latest_safe_correction = correction.copy()
        else:
            gate_rejections += 1
        if update.correction.updated:
            correction_updates += 1
            if first_closure_keyframe is None:
                first_closure_keyframe = update.keyframe_index
        max_correction_translation_m = max(
            max_correction_translation_m, float(np.linalg.norm(latest_safe_correction[:2])))
        max_correction_rotation_deg = max(
            max_correction_rotation_deg,
            abs(float(np.rad2deg(wrap_angle(latest_safe_correction[2])))))
        kf = online_tracker.keyframes[update.keyframe_index]
        online_poses.append(compose_pose(latest_safe_correction, kf.raw_pose))
    tail_update = online_tracker.flush()
    if tail_update is not None and tail_update.keyframe_index is not None and tail_update.correction is not None:
        correction = np.asarray(tail_update.correction.pose, dtype=float)
        if correction_within_gate(correction, config):
            latest_safe_correction = correction.copy()
        else:
            gate_rejections += 1
        if tail_update.correction.updated:
            correction_updates += 1
            if first_closure_keyframe is None:
                first_closure_keyframe = tail_update.keyframe_index
        max_correction_translation_m = max(
            max_correction_translation_m, float(np.linalg.norm(latest_safe_correction[:2])))
        max_correction_rotation_deg = max(
            max_correction_rotation_deg,
            abs(float(np.rad2deg(wrap_angle(latest_safe_correction[2])))))
        kf = online_tracker.keyframes[tail_update.keyframe_index]
        online_poses.append(compose_pose(latest_safe_correction, kf.raw_pose))
    if len(online_poses) != len(keyframes):
        raise RuntimeError(
            f"online keyframe count {len(online_poses)} != offline {len(keyframes)}")
    online_poses_arr = np.asarray(online_poses, dtype=float)
    online_metrics, _ = _evaluate_pose(
        keyframes, online_poses_arr, truth_ticks, truth_values, truth_yaw_unwrapped,
        args.alignment_window_s, alignment=raw_alignment)
    sorted_step_ms = sorted(online_step_ms)

    def percentile(values, p):
        if not values:
            return 0.0
        index = (len(values) - 1) * p / 100.0
        lower = int(index)
        upper = min(lower + 1, len(values) - 1)
        frac = index - lower
        return values[lower] * (1.0 - frac) + values[upper] * frac

    online_summary = {
        "keyframes": len(online_tracker.keyframes),
        "closure_sets_equal": bool(
            [(c.target_index, c.source_index) for c in loop_result.closures]
            == [(c.target_index, c.source_index) for c in online_tracker.closures]),
        "offline_final_correction_pose": [
            round(float(v), 6)
            for v in compose_pose(optimized_poses[-1], invert_pose(raw_poses[-1]))
        ],
        "last_closure_source_offline": loop_result.closures[-1].source_index if loop_result.closures else None,
        "last_closure_source_online": online_tracker.closures[-1].source_index if online_tracker.closures else None,
        "candidate_pairs": online_tracker.candidate_pairs,
        "accepted_pairs": online_tracker.accepted_pairs,
        "selected_closures": len(online_tracker.closures),
        "optimizations": online_tracker.optimizations,
        "correction_updates": correction_updates,
        "gate_rejections": gate_rejections,
        "first_closure_keyframe": first_closure_keyframe,
        "max_correction_translation_m": round(max_correction_translation_m, 4),
        "max_correction_rotation_deg": round(max_correction_rotation_deg, 4),
        "latest_correction_pose": [round(float(v), 6) for v in online_tracker.latest_correction],
        "step_ms_p50": round(percentile(sorted_step_ms, 50.0), 3),
        "step_ms_p95": round(percentile(sorted_step_ms, 95.0), 3),
        "step_ms_max": round(max(sorted_step_ms), 3),
        "total_step_ms": round(sum(online_step_ms), 3),
        "metrics": {
            "raw_keyframe": raw_metrics,
            "online_causal_keyframe": online_metrics,
        },
    }

    def truth_pose_flu(t_sec: float) -> np.ndarray:
        x_n = np.interp(t_sec, truth_ticks, truth_values[:, 0])
        y_n = np.interp(t_sec, truth_ticks, truth_values[:, 1])
        yaw_n = np.interp(t_sec, truth_ticks, truth_yaw_unwrapped)
        return np.array([float(x_n), float(-y_n), float(-yaw_n)], dtype=float)

    def relative_error_stats(edges) -> dict:
        xy_cm: list[float] = []
        yaw_deg: list[float] = []
        for measurement, truth_measurement in edges:
            error = compose_pose(invert_pose(truth_measurement), measurement)
            xy_cm.append(float(np.linalg.norm(error[:2]) * 100.0))
            yaw_deg.append(abs(float(np.rad2deg(wrap_angle(error[2])))))
        return _stats_summary(xy_cm, yaw_deg)

    loop_icp_edges = []
    loop_raw_edges = []
    for closure in loop_result.closures:
        j, k = closure.target_index, closure.source_index
        truth_meas = compose_pose(
            invert_pose(truth_pose_flu(keyframes[j].stamp_ns * 1e-9)),
            truth_pose_flu(keyframes[k].stamp_ns * 1e-9),
        )
        raw_meas = compose_pose(invert_pose(raw_poses[j]), raw_poses[k])
        loop_icp_edges.append((closure.measurement_pose, truth_meas))
        loop_raw_edges.append((raw_meas, truth_meas))
    odom_edges = []
    for i in range(len(keyframes) - 1):
        raw_meas = compose_pose(invert_pose(raw_poses[i]), raw_poses[i + 1])
        truth_meas = compose_pose(
            invert_pose(truth_pose_flu(keyframes[i].stamp_ns * 1e-9)),
            truth_pose_flu(keyframes[i + 1].stamp_ns * 1e-9),
        )
        odom_edges.append((raw_meas, truth_meas))

    translation_delta = np.linalg.norm(
        optimized_poses[:, :2] - raw_poses[:, :2], axis=1)
    rotation_delta = np.abs(np.rad2deg([
        wrap_angle(float(a) - float(b))
        for a, b in zip(optimized_poses[:, 2], raw_poses[:, 2])
    ]))

    summary = {
        "run": str(run.resolve().relative_to(ROOT)) if run.resolve().is_relative_to(ROOT) else str(run),
        "bag": (str(db_path.resolve().relative_to(ROOT))
                if db_path.resolve().is_relative_to(ROOT) else str(db_path)),
        "config": asdict(config),
        "alignment_window_s": args.alignment_window_s,
        "raw_scans": len(samples),
        "keyframes": len(keyframes),
        "median_keyframe_points": int(np.median([len(kf.points_xy_m) for kf in keyframes])),
        "loop_search": {
            "candidate_pairs": loop_result.candidate_pairs,
            "accepted_pairs": loop_result.accepted_pairs,
            "selected_closures": len(loop_result.closures),
        },
        "graph_delta": {
            "mean_translation_m": round(float(translation_delta.mean()), 4),
            "max_translation_m": round(float(translation_delta.max()), 4),
            "max_rotation_deg": round(float(rotation_delta.max()), 4),
        },
        "metrics": {
            "raw_keyframe": raw_metrics,
            "optimized_keyframe": opt_metrics,
        },
        "diagnostics_truth_only": {
            "loop_icp": relative_error_stats(loop_icp_edges),
            "loop_raw_relative": relative_error_stats(loop_raw_edges),
            "odom_edge": relative_error_stats(odom_edges),
        },
    }
    summary["online_causal"] = online_summary
    offline_passed = bool(
        keyframes
        and loop_result.closures
        and opt_metrics["xy_rmse_cm"] < 0.9 * raw_metrics["xy_rmse_cm"]
        and opt_metrics["xy_end_cm"] < 0.8 * raw_metrics["xy_end_cm"]
        and opt_metrics["yaw_rmse_deg"] <= raw_metrics["yaw_rmse_deg"] + 0.05
    )
    online_passed = bool(
        online_tracker.closures
        and online_metrics["xy_rmse_cm"] < raw_metrics["xy_rmse_cm"]
        and online_metrics["xy_end_cm"] < raw_metrics["xy_end_cm"]
        and online_metrics["yaw_rmse_deg"] <= raw_metrics["yaw_rmse_deg"] + 0.05
    )
    summary["offline_passed"] = offline_passed
    summary["online_passed"] = online_passed
    summary["passed"] = offline_passed and online_passed
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
