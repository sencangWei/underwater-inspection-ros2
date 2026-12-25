#!/usr/bin/env python3
"""Summarize and score clear-water B0 blind-goal / round-trip evidence runs."""
from __future__ import annotations

import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
import sqlite3
import sys
from pathlib import Path


def _json(path: Path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def _jsonl(path: Path):
    rows = []
    try:
        with path.open() as handle:
            for line in handle:
                if line.strip():
                    rows.append(json.loads(line))
    except (OSError, ValueError):
        pass
    return rows


def _type4_rows(db_path: Path) -> int | None:
    if not db_path.is_file():
        return None
    try:
        con = sqlite3.connect(f"file:{db_path}?mode=ro", uri=True)
        plain = con.execute(
            "select count(*) from Link where type=4").fetchone()[0]
        pairs = con.execute(
            "select count(*) from (select min(from_id,to_id) a, "
            "max(from_id,to_id) b from Link where type=4 group by a,b)").fetchone()[0]
        nodes = con.execute("select count(*) from Node").fetchone()[0]
        con.close()
        return {"rows": int(plain), "pairs": int(pairs), "nodes": int(nodes)}
    except sqlite3.Error:
        return None


def summarize_run(run_dir: Path, *, round_trip: bool | None = None) -> dict:
    name = run_dir.name
    if round_trip is None:
        round_trip = "roundtrip" in name

    summary = _json(run_dir / "summary.json") or {}
    pilot = _jsonl(run_dir / "pilot.jsonl")
    nav2 = _jsonl(run_dir / "nav2_replan.jsonl")
    echo = _json(run_dir / "echo_pose_graph_summary.json") or {}
    unified = _json(run_dir / "unified_map_tf_summary.json") or {}

    loss = [r for r in pilot if r.get("event") == "tracking_loss"]
    resumed = [r for r in pilot if r.get("event") == "tracking_resumed"]
    pauses_ms = [float(r.get("pause_ns", 0)) / 1e6 for r in resumed]
    goals = [r for r in pilot if r.get("event") == "goal_arrival_latched"]
    fails = [r for r in pilot if r.get("event") == "run_failed"]
    fallbacks = [r for r in nav2 if r.get("event") == "nav2_base_fallback"]
    replan_failed = sum(
        1 for r in nav2 if r.get("event") == "nav2_replan_failed")
    exits = summary.get("process_exit") or {}
    type4 = _type4_rows(run_dir / "rtabmap.db")

    return {
        "name": name,
        "round_trip": bool(round_trip),
        "completed": bool(summary.get("completed")),
        "stonefish_exit": exits.get("stonefish"),
        "tracking_loss_count": len(loss),
        "tracking_recovery_count": len(resumed),
        "tracking_loss_max_pause_ms": round(max(pauses_ms), 1) if pauses_ms else 0.0,
        "tracking_loss_total_pause_ms": round(sum(pauses_ms), 1),
        "tracking_loss_causes": sorted({r.get("cause") for r in loss if r.get("cause")}),
        "goal_latches": [
            {"position": r.get("position"), "stamp_ns": r.get("source_ns")}
            for r in goals
        ],
        "run_failed_reasons": sorted({r.get("reason") for r in fails if r.get("reason")}),
        "fallback_count": len(fallbacks),
        "fallback_reasons": [r.get("reason") for r in fallbacks],
        "nav2_replan_failed": replan_failed,
        "keyframes": echo.get("keyframes"),
        "selected_closures": echo.get("selected_closures"),
        "rtab_links_queued": echo.get("rtab_links_queued"),
        "rtab_links_sent": echo.get("rtab_links_sent"),
        "rtab_links_not_in_wm": echo.get("rtab_links_not_in_wm"),
        "rtab_links_failed": echo.get("rtab_links_failed"),
        "rtab_type4_rows": type4["rows"] if type4 else 0,
        "rtab_type4_pairs": type4["pairs"] if type4 else 0,
        "rtab_nodes": type4["nodes"] if type4 else 0,
        "unified_max_translation_m": unified.get("max_discrepancy_translation_m"),
        "unified_max_rotation_rad": unified.get("max_discrepancy_rotation_rad"),
    }


def evaluate(run: dict, *, max_fallback: int = 0,
             max_tracking_loss_pause_ms: float = 2000.0,
             require_rtab_links: bool = False) -> list[str]:
    failures = []
    if not run["completed"]:
        failures.append("not_completed")
    if run["stonefish_exit"] != 0:
        failures.append(f"stonefish_exit={run['stonefish_exit']}")
    if run["run_failed_reasons"]:
        failures.append("run_failed:" + ",".join(run["run_failed_reasons"]))
    expected_goals = 2 if run["round_trip"] else 1
    if len(run["goal_latches"]) < expected_goals:
        failures.append(f"goal_latches={len(run['goal_latches'])}<{expected_goals}")
    if run["fallback_count"] > max_fallback:
        failures.append(f"fallback={run['fallback_count']}>{max_fallback}")
    if run["tracking_loss_max_pause_ms"] > max_tracking_loss_pause_ms:
        failures.append(
            f"loss_pause_ms={run['tracking_loss_max_pause_ms']}>{max_tracking_loss_pause_ms}")
    if run["rtab_links_failed"]:
        failures.append(f"rtab_links_failed={run['rtab_links_failed']}")
    if require_rtab_links and (run["rtab_type4_pairs"] <= 0):
        failures.append("no_rtab_user_closures")
    return failures


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--max-fallback", type=int, default=0)
    parser.add_argument("--max-tracking-loss-pause-ms", type=float, default=2000.0)
    parser.add_argument("--require-rtab-links", action="store_true")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)

    runs = []
    failed_total = 0
    for run_dir in args.runs:
        if not run_dir.is_dir():
            print(f"skip missing {run_dir}", file=sys.stderr)
            continue
        run = summarize_run(run_dir)
        reasons = evaluate(run, max_fallback=args.max_fallback,
                           max_tracking_loss_pause_ms=args.max_tracking_loss_pause_ms,
                           require_rtab_links=args.require_rtab_links)
        run["failures"] = reasons
        runs.append(run)
        failed_total += bool(reasons)
        print(
            f"{run['name']}: {'PASS' if not reasons else 'FAIL'} "
            f"completed={run['completed']} goals={len(run['goal_latches'])} "
            f"loss={run['tracking_loss_count']}(max {run['tracking_loss_max_pause_ms']}ms) "
            f"fallback={run['fallback_count']} "
            f"echo_kf={run['keyframes']} selected={run['selected_closures']} "
            f"rtab_type4={run['rtab_type4_rows']} rows/"
            f"{run['rtab_type4_pairs']} pairs "
            f"unified_xy={run['unified_max_translation_m']}"
            + (f" failures={','.join(reasons)}" if reasons else ""))

    report = {
        "runs": runs,
        "passed": len(runs) - failed_total,
        "total": len(runs),
        "criteria": {
            "max_fallback": args.max_fallback,
            "max_tracking_loss_pause_ms": args.max_tracking_loss_pause_ms,
            "require_rtab_links": args.require_rtab_links,
        },
    }
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2) + "\n")
    return 0 if failed_total == 0 and runs else 1


if __name__ == "__main__":
    raise SystemExit(main())
