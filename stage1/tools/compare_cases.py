#!/usr/bin/env python3
"""Summarize phase-1 runs without turning completed captures into acceptance claims."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def inspect_run(run):
    summary = json.loads((run / "summary.json").read_text())
    audit = json.loads((run / "audit" / "audit.json").read_text())
    with (run / "trajectory.csv").open() as file:
        rows = list(csv.DictReader(file))
    flat = [row for row in rows if row["segment"] == "straight"]
    if not flat:
        flat = rows
    err_e = [float(row["y_truth"]) - float(row["y_ref"]) for row in flat]
    err_z = [float(row["z_truth"]) - float(row["z_ref"]) for row in flat]
    flow_y = [float(row["current_y"]) for row in rows]
    checks = {role: {"recorded_hz": info["bag_record_clock"]["rate_hz"],
                     "count": info["decoded_count"], "rate_check": info.get("rate_check")}
              for role, info in audit["streams"].items() if role != "truth"}
    return {
        "run": str(run), "case": summary["case"], "source": summary["feedback_source"],
        "capture_complete": summary["case_run_complete"],
        "simulator_exit": summary["process_exit"].get("stonefish"),
        "attempts_in_this_row": 1,
        "trajectory_csv": str(run / "trajectory.csv"),
        "east_error_mean_m_over_samples": statistics.fmean(err_e),
        "east_error_rms_m_over_samples": math.sqrt(statistics.fmean(e*e for e in err_e)),
        "east_error_abs_peak_m": max(map(abs, err_e)),
        "depth_error_abs_peak_m": max(map(abs, err_z)),
        "commanded_current_y_min_max_mps": [min(flow_y), max(flow_y)],
        "saturation_warnings": summary["allocator_saturation_warnings"],
        "streams": checks,
        "gps_absent_from_recording": audit["gps_absent_from_recording"],
        "msis": audit["streams"]["msis"]["beam_profile"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    results = [inspect_run(run) for run in args.runs]
    args.output.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
