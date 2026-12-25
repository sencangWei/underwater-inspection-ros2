"""Score a completed T2 ROS replay at common physical sampling instants."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import csv
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from t2_acoustic_inertial_shadow import load_rows, quat, stamp, vec


def aligned_errors(ticks, xy, native_times, native_poses, truth_times, truth_poses):
    def match(known, poses):
        if not np.all(np.diff(known) > 0) or not known[0] <= ticks[0] <= ticks[-1] <= known[-1]:
            raise ValueError("missing ordered pose bracket")
        p = np.stack([np.interp(ticks, known, column) for column in poses[:, :2].T], axis=1)
        origin = ticks[0]
        q = Slerp((known-origin).astype(float), Rotation.from_quat(poses[:, 2:]))(0.)
        forward = q.apply([1., 0., 0.])
        return p-p[0], np.arctan2(forward[1], forward[0])

    if not np.all(np.diff(ticks) > 0):
        raise ValueError("correction source ticks are not strictly ordered")
    base, native_yaw = match(native_times, native_poses)
    reference, truth_yaw = match(truth_times, truth_poses)
    theta = truth_yaw + native_yaw
    c, s = np.cos(theta), np.sin(theta)
    ned = np.array([[c, s], [s, -c]])  # Native Z-up XY to NED, plus one fixed initial yaw.
    return reference, base@ned.T, (xy-xy[0])@ned.T


def score(capture, run, out):
    from nav_msgs.msg import Odometry

    info = json.loads((run/"summary.json").read_text())
    base_command = json.loads((run/"native-replay/command.json").read_text())
    if not info["passed"] or info["truth_or_actuation_replayed"] or Path(base_command["capture"]) != capture:
        raise ValueError("not a successful no-truth replay of the specified capture")
    with (run/"xy.csv").open() as f:
        stream = list(csv.DictReader(f))
    with (run/"native-replay/odometry-pose.csv").open() as f:
        native = list(csv.DictReader(f))
    if any(r["control_valid"] != "False" for r in stream):
        raise ValueError("expected diagnostic-only outputs")
    sonar_off = info.get("native_sonar_factors_active") is False
    if sonar_off and not (base_command.get("paired_sonar_ab") is True
                          and base_command.get("paired_marginals") == "full-target-qr"
                          and base_command["environment"]["STAGE2_RELATIVE_XY_MODE"] == "off"):
        raise ValueError("shadow must hold native sonar off through the frozen QR replay")
    bag, = (capture/"raw").glob("*.db3")
    with sqlite3.connect(bag.as_uri()+"?mode=ro", uri=True) as db:
        truth = [m for _, m in load_rows(db, "/bluerov2/odometry", Odometry)]
    if any(m.header.frame_id != "world_ned" for m in truth):
        raise ValueError("expected NED scoring-only truth")
    ticks = np.array([int(r["source_ns"]) for r in stream], dtype=np.int64)
    xy = np.array([[float(r["x_m"]), float(r["y_m"])] for r in stream])
    native_times = np.array([int(r["source_ns"]) for r in native], dtype=np.int64)
    native_poses = np.array([[float(r[k]) for k in ("x_m", "y_m", "qx", "qy", "qz", "qw")] for r in native])
    truth_times = np.array([stamp(m) for m in truth])
    truth_poses = np.array([vec(m.pose.pose.position)[:2]+quat(m.pose.pose.orientation) for m in truth])
    ref, base, corrected = aligned_errors(ticks, xy, native_times, native_poses, truth_times, truth_poses)
    fresh = np.array([r["recent_acoustic"] == "True" for r in stream])
    base_error, xy_error = [np.linalg.norm(p-ref, axis=1) for p in (base, corrected)]
    estimate_errors = dict(native_rms_m=base_error,causal_xy_rms_m=xy_error)
    if stream and "imu_only_x_m" in stream[0]:
        shadow_imu = np.array([[float(r["imu_only_x_m"]),float(r["imu_only_y_m"])] for r in stream])
        _, _, imu = aligned_errors(ticks, shadow_imu, native_times, native_poses, truth_times, truth_poses)
        estimate_errors["attitude_aided_imu_only_rms_m"] = np.linalg.norm(imu-ref,axis=1)
    summary = dict(samples=len(ticks), fresh_samples=int(fresh.sum()), truth_used_only_for_scoring=True,
                   native_sonar_factors_active=info.get("native_sonar_factors_active"))
    for label, mask in (("entire_task", np.ones(len(ticks), dtype=bool)), ("fresh_only", fresh)):
        summary[label] = {name: round(float(np.sqrt(np.mean(err[mask]**2))), 6)
                          for name, err in estimate_errors.items()}
    out.mkdir(parents=True, exist_ok=False)
    with (out/"error.csv").open("x", newline="") as log:
        writer = csv.writer(log)
        writer.writerow(("task_s", "native_error_m", "causal_xy_error_m", "recent_acoustic",
                         "truth_n", "truth_e", "native_n", "native_e", "causal_n", "causal_e"))
        writer.writerows((t, a, b, v, *rt, *nb, *ce) for t, a, b, v, rt, nb, ce in
                         zip((ticks-ticks[0])/1e9, base_error, xy_error, fresh, ref, base, corrected))
    (out/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("capture", "run", "out"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    score(args.capture.resolve(), args.run.resolve(), args.out.resolve())
