#!/usr/bin/env python3
"""Offline comparison entry for visual_rtab vs sonar_graph recorded runs.

Each run directory is scored with the existing unified-frame scorer (raw
provisional odometry vs map-corrected /stage3/live_tf against truth in the raw
bag).  The script also collects Echo/Omni summaries and RTAB-Map DB link counts
so the two backends can be compared on the same footing once both live modes
have been recorded.
"""

from __future__ import annotations

import argparse
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
for p in (ROOT / "src", ROOT, ROOT / "stage3", HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from score_unified_frame_ab import _score_run

BACKENDS = ("visual_rtab", "sonar_graph")
METRIC_KEYS = ("xy_rmse_m", "xy_max_m", "xy_end_m",
               "z_rmse_m", "z_end_m",
               "yaw_rmse_deg", "yaw_max_deg", "yaw_end_deg")


def _read_json(path: Path):
    return json.loads(path.read_text()) if path.is_file() else None


def _rtab_db_summary(run: Path):
    db_path = run / "rtabmap.db"
    if not db_path.is_file():
        return None
    db = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
    try:
        nodes = db.execute("select count(*) from Node").fetchone()[0]
        counts = {
            str(link_type): int(count)
            for link_type, count in db.execute(
                "select type,count(*) from Link group by type")
        }
        rows = db.execute("select from_id,to_id from Link where type=4").fetchall()
    finally:
        db.close()
    pairs = {(min(a, b), max(a, b)) for a, b in rows}
    return {
        "nodes": int(nodes),
        "link_type_counts": counts,
        "user_closure_rows": int(counts.get("4", 0)),
        "user_closure_pairs": len(pairs),
    }


def _selected_echo_summary(run: Path):
    data = _read_json(run / "echo_pose_graph_summary.json")
    if data is None:
        return None
    keys = (
        "scans", "keyframes", "candidate_pairs", "accepted_pairs",
        "selected_closures", "optimizations", "correction_publishes",
        "step_ms_p50", "step_ms_p95", "step_ms_max",
        "rtab_nodes_seen", "rtab_links_queued", "rtab_links_sent",
        "rtab_links_failed", "rtab_links_no_node", "rtab_links_timed_out",
        "rtab_service_unavailable", "extra_scan_stats",
    )
    return {key: data.get(key) for key in keys if key in data}


def _selected_omni_summary(run: Path):
    data = _read_json(run / "omni_scan_publisher_summary.json")
    if data is None:
        return None
    return {
        side: {
            key: values.get(key)
            for key in ("frames", "published", "decode_errors")
        }
        for side, values in data.get("sensors", {}).items()
    }


def _run_record(run: Path, label: str):
    score = _score_run(run)
    route = (_read_json(run / "live_route.json")
             or _read_json(run / "config_snapshot/live_route.json") or {})
    return {
        "run": run.name,
        "label": label,
        "recorded_backend": route.get("global_map_backend"),
        "recorded_echo_pose_graph": route.get("echo_pose_graph"),
        "recorded_map_fusion_echo_weight": route.get("map_fusion_echo_weight"),
        "completed": score.get("completed"),
        "tracking_loss_count": score.get("tracking_loss_count"),
        "tracking_recovery_count": score.get("tracking_recovery_count"),
        "task_duration_s": score.get("task_duration_s"),
        "raw": score.get("raw"),
        "mapcorr": score.get("mapcorr"),
        "echo_pose_graph": _selected_echo_summary(run),
        "omni": _selected_omni_summary(run),
        "rtab_db": _rtab_db_summary(run),
    }


def _mean_std(values):
    values = [float(v) for v in values if v is not None]
    if not values:
        return None
    array = np.asarray(values, dtype=float)
    return {
        "mean": round(float(array.mean()), 6),
        "std": round(float(array.std(ddof=1)) if len(array) > 1 else 0.0, 6),
        "n": int(len(values)),
    }


def aggregate_backend(records):
    aggregate = {"run_count": len(records)}
    for section in ("raw", "mapcorr"):
        for key in METRIC_KEYS:
            aggregate[f"{section}.{key}"] = _mean_std(
                record.get(section, {}).get(key) for record in records)
    for key in ("tracking_loss_count", "tracking_recovery_count",
                "task_duration_s"):
        aggregate[key] = _mean_std(record.get(key) for record in records)
    for key, path in (
        ("echo.keyframes", ("echo_pose_graph", "keyframes")),
        ("echo.selected_closures", ("echo_pose_graph", "selected_closures")),
        ("echo.rtab_links_sent", ("echo_pose_graph", "rtab_links_sent")),
        ("rtab.user_closure_pairs", ("rtab_db", "user_closure_pairs")),
    ):
        aggregate[key] = _mean_std(
            ((record.get(path[0]) or {}).get(path[1])) for record in records)
    return aggregate


def _resolve_run_path(base: Path, value):
    path = Path(value)
    return path if path.is_absolute() else base / path


def load_runs(args):
    runs = {backend: [] for backend in BACKENDS}
    cli_fields = {"visual_rtab": "visual_run", "sonar_graph": "sonar_run"}
    for backend in BACKENDS:
        for value in getattr(args, cli_fields[backend], []):
            runs[backend].append(value.resolve())
    if args.manifest is not None:
        manifest = json.loads(args.manifest.read_text())
        base = Path(manifest.get("root", args.manifest.parent)).resolve()
        mapping = manifest.get("backends", manifest)
        for backend in BACKENDS:
            entries = mapping.get(backend, [])
            if isinstance(entries, str):
                entries = [entries]
            for entry in entries:
                runs[backend].append(_resolve_run_path(base, entry).resolve())
    for backend in BACKENDS:
        unique = []
        for run in runs[backend]:
            if run not in unique:
                unique.append(run)
        runs[backend] = unique
    return runs


def compare_runs(runs):
    result = {
        "purpose": "offline comparison of visual_rtab vs sonar_graph recorded runs",
        "backends": {},
    }
    for backend in BACKENDS:
        records = []
        for run in runs.get(backend, []):
            if not run.is_dir():
                raise SystemExit(f"missing run directory for {backend}: {run}")
            records.append(_run_record(run, backend))
        result["backends"][backend] = {
            "runs": records,
            "aggregate": aggregate_backend(records),
        }
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--visual-run", action="append", default=[],
                        type=Path, help="recorded visual_rtab run directory (repeatable)")
    parser.add_argument("--sonar-run", action="append", default=[],
                        type=Path, help="recorded sonar_graph run directory (repeatable)")
    parser.add_argument("--manifest", type=Path, default=None,
                        help="JSON with optional root and backends->list of run paths")
    parser.add_argument("--summary", type=Path, default=None)
    args = parser.parse_args()
    runs = load_runs(args)
    if not any(runs.values()):
        parser.error("provide at least one --visual-run, --sonar-run or --manifest")
    result = compare_runs(runs)
    text = json.dumps(result, indent=2)
    if args.summary is not None:
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
