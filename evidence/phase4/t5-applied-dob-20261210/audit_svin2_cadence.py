"""Audit applied-DOB timing prerequisites from already admitted pilot samples."""

import json
import math
from pathlib import Path
from statistics import median

PHASE = Path(__file__).resolve().parents[1]
RUNS = {
    "B0_svin2_hold_smoke_42": "svin2",
    "rehearsal_20261210/cloud_b0_102": "svin2",
    "4090d_latency_t2_720p_20261210/b0_109": "svin2",
    "b0-720p-followthrough-20261210/B0_svin2_hold_smoke_115_failed": "svin2",
    "b0-720p-followthrough-20261210/B0_svin2_hold_smoke_117_failed": "svin2",
    "T5_truth_hold_physics_67": "truth",
    "T5_truth_hold_physics_68": "truth",
}
STEP_NS = 10_000_000
MAX_AGE_NS = 40_000_000
MAX_GAP_NS = 5 * STEP_NS


def quantiles_ms(values):
    points = sorted(values)
    if not points:
        return None
    return dict(
        zip(
            ("min", "median", "p95_nearest_rank", "max"),
            (round(x / 1e6, 5) for x in (
                points[0], median(points), points[math.ceil(.95 * len(points)) - 1], points[-1]
            )),
        )
    )


def audit(path, feedback):
    ages, first_ages, gaps = [], [], []
    previous = None
    within_budget = aligned = 0
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row["event"] != "hold_sample":
                continue
            if row["feedback_source"] != feedback:
                raise ValueError(f"unexpected feedback source in {path}")
            stamp = row.get("pose_stamp_ns")
            velocity = row.get("velocity_ne_mps")
            if type(stamp) is not int or not velocity or not all(map(math.isfinite, velocity)):
                continue
            age = row["source_ns"] - stamp
            ages.append(age)
            key = (row["feedback_epoch"], stamp)
            if key == previous:
                continue
            first_ages.append(age)
            if previous and previous[0] == key[0]:
                step = stamp - previous[1]
                gaps.append(step)
                within_budget += 0 < step <= MAX_GAP_NS
                aligned += STEP_NS <= step <= MAX_GAP_NS and step % STEP_NS == 0
            previous = key
    return {
        "feedback": feedback,
        "valid_pilot_samples": len(ages),
        "pilot_samples_0_to_40ms_age": sum(0 <= age <= MAX_AGE_NS for age in ages),
        "pilot_sample_age_ms": quantiles_ms(ages),
        "distinct_observed_stamps_per_epoch": len(first_ages),
        "first_observed_sample_age_ms": quantiles_ms(first_ages),
        "within_epoch_stamp_advances": len(gaps),
        "within_50ms": within_budget,
        "within_50ms_on_10ms_grid": aligned,
        "within_epoch_gap_ms": quantiles_ms(gaps),
    }


if __name__ == "__main__":
    print(json.dumps({
        name: audit(PHASE / name / "pilot.jsonl", feedback)
        for name, feedback in RUNS.items()
    }, indent=2))
