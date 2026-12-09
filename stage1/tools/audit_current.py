#!/usr/bin/env python3
"""Compare requested and physics-applied current vectors in one stage 1 recording."""

import argparse
import csv
import json
from pathlib import Path

from geometry_msgs.msg import Vector3
import numpy as np
from rclpy.serialization import deserialize_message

from audit_bag import bag_files, read_only


TOPICS = {
    "/stage1/current/velocity": "requested",
    "/stage1_sim/current_velocity_applied": "applied",
}


def audit(run):
    samples = {label: [] for label in TOPICS.values()}
    for path in bag_files(run / "raw"):
        with read_only(path) as conn:
            for stamp, name, raw in conn.execute(
                "SELECT m.timestamp, t.name, m.data FROM messages m JOIN topics t ON t.id=m.topic_id "
                "WHERE t.name IN (?, ?) ORDER BY m.timestamp", tuple(TOPICS)
            ):
                v = deserialize_message(raw, Vector3)
                samples[TOPICS[name]].append((stamp, v.x, v.y, v.z))
    for label, rows in samples.items():
        rows.sort()
        if len(rows) < 2:
            raise ValueError(f"not enough {label} vectors in {run}")
    origin = min(rows[0][0] for rows in samples.values())
    result = {"time_basis": "rosbag record time", "frame": "NED, velocity toward bearing clockwise from north"}
    requested = np.array([row[1:] for row in samples["requested"]])
    with (run / "current_vectors.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["stream", "relative_s", "north_mps", "east_mps", "down_mps", "speed_mps", "bearing_deg_unwrapped"])
        for label, rows in samples.items():
            times = np.array([(r[0] - origin) * 1e-9 for r in rows])
            vectors = np.array([row[1:] for row in rows])
            speed = np.linalg.norm(vectors[:, :2], axis=1)
            bearing = np.degrees(np.unwrap(np.arctan2(vectors[:, 1], vectors[:, 0])))
            bearing[speed < 1e-9] = np.nan
            valid_bearing = bearing[np.isfinite(bearing)]
            result[label] = {
                "samples": len(rows),
                "rate_hz": (len(rows) - 1) / float(times[-1] - times[0]),
                "speed_min_max_mps": [float(speed.min()), float(speed.max())],
                "bearing_min_max_deg_unwrapped": None if not valid_bearing.size else
                    [float(valid_bearing.min()), float(valid_bearing.max())],
            }
            for t, vector, speed_sample, heading in zip(times, vectors, speed, bearing):
                writer.writerow([label, t, *vector, speed_sample, heading if np.isfinite(heading) else ""])
            if label == "applied":
                result["applied_vectors_matching_a_recorded_request"] = sum(
                    bool(np.any(np.max(np.abs(requested - vector), axis=1) < 1e-6)) for vector in vectors
                )
    errors = []
    with (run / "trajectory.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            if row["segment"] not in ("hold", "fixed_pose"):
                continue
            dx, dy, yaw = [float(row[f"{key}_truth"]) - float(row[f"{key}_ref"]) for key in ("x", "y", "yaw")]
            errors.append((np.hypot(dx, dy), abs(np.degrees(np.arctan2(np.sin(yaw), np.cos(yaw))))))
    if errors:
        xy, heading = np.array(errors).T
        result["hold_truth_error"] = {"samples": len(errors), "horizontal_rmse_m": float(np.sqrt(np.mean(xy**2))),
                                      "horizontal_max_m": float(xy.max()), "yaw_abs_max_deg": float(heading.max())}
    with (run / "current_audit.json").open("x") as f:
        f.write(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    print(json.dumps(audit(parser.parse_args().run), indent=2))
