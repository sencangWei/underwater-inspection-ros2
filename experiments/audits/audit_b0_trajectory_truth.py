#!/usr/bin/env python3
"""Offline ATE/RPE of the admitted feedback odometry against recorded truth.

Reads ``/bluerov2/odometry`` (simulator truth, evaluation only) and
``/stage2/feedback/odometry`` (the pose contract published to the pilot) from
``<run>/raw/raw_0.db3``.  Both are expressed in the initial feedback frame
(x along initial heading); ATE is reported before and after a rigid 2-D
alignment and RPE is reported over 1 s intervals.
"""
import argparse
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

TRUTH = '/bluerov2/odometry'
FEEDBACK = '/stage2/feedback/odometry'


def yaw_of(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


def read_odom(db, topic):
    tid = db.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
    if tid is None:
        raise ValueError(f'missing topic {topic}')
    rows = []
    for data, in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY id', (tid[0],)):
        msg = deserialize_message(data, Odometry)
        p = msg.pose.pose.position
        rows.append((msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, p.x, p.y, p.z, yaw_of(msg)))
    return np.asarray(rows, dtype=float)


def interp(truth, stamps):
    return np.stack([np.interp(stamps, truth[:, 0], truth[:, i]) for i in range(1, 5)], axis=1)


def align_2d(est, ref):
    """Rigid SE(2) Umeyama alignment of est onto ref; returns aligned est."""
    mu_e, mu_r = est.mean(axis=0), ref.mean(axis=0)
    e, r = est - mu_e, ref - mu_r
    # Rotation minimising ||R e - r||: R = [[c, -s], [s, c]]
    c = float(np.sum(e[:, 0] * r[:, 0] + e[:, 1] * r[:, 1]))
    s = float(np.sum(e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0]))
    ang = math.atan2(s, c)
    rot = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    return (e @ rot.T + mu_r), ang


def rpe(est, ref, stamps_ns, interval_s=1.0):
    """Relative translation error over intervals of about ``interval_s``."""
    step_ns = interval_s * 1e9
    idx = np.clip(np.searchsorted(stamps_ns, stamps_ns + step_ns), 0, len(stamps_ns) - 1)
    start = np.arange(len(stamps_ns))
    valid = idx > start
    if not np.any(valid):
        return None
    d_est = est[idx[valid]] - est[start[valid]]
    d_ref = ref[idx[valid]] - ref[start[valid]]
    return float(np.sqrt(np.mean(np.sum((d_est - d_ref) ** 2, axis=1))))


def score_run(run, truth_pos=None, est_pos=None):
    with sqlite3.connect((run / 'raw/raw_0.db3').resolve().as_uri() + '?mode=ro', uri=True) as db:
        truth = read_odom(db, TRUTH) if truth_pos is None else truth_pos
        feedback = read_odom(db, FEEDBACK) if est_pos is None else est_pos
    if len(truth) < 2 or len(feedback) < 2:
        raise ValueError('insufficient odometry samples')
    truth = truth[np.argsort(truth[:, 0])]
    stamps = feedback[:, 0]
    assert np.all(np.diff(stamps) > 0), 'non-monotonic feedback clock'
    anchor = interp(truth, stamps[:1])[0]
    truth_rows = interp(truth, stamps)
    cy, sy = math.cos(anchor[3]), math.sin(anchor[3])
    dx = truth_rows[:, 0] - anchor[0]
    dy = truth_rows[:, 1] - anchor[1]
    truth_xy = np.column_stack((cy * dx + sy * dy, -sy * dx + cy * dy))
    est_xy = feedback[:, 1:3]
    err = est_xy - truth_xy
    aligned, ang = align_2d(est_xy, truth_xy)
    err_aligned = aligned - truth_xy
    dxy = np.diff(est_xy, axis=0)
    dt = np.diff(stamps) / 1e9
    move = np.hypot(dxy[:, 0], dxy[:, 1])
    return dict(
        run=run.name, samples=len(stamps), span_s=float((stamps[-1] - stamps[0]) / 1e9),
        ate_rmse_anchored_m=float(np.sqrt(np.mean(np.sum(err ** 2, axis=1)))),
        ate_rmse_aligned_m=float(np.sqrt(np.mean(np.sum(err_aligned ** 2, axis=1)))),
        ate_max_aligned_m=float(np.max(np.hypot(err_aligned[:, 0], err_aligned[:, 1]))),
        alignment_rot_rad=float(ang),
        z_rmse_m=float(np.sqrt(np.mean((feedback[:, 3] - truth_rows[:, 2]) ** 2))),
        rpe_1s_rmse_m=rpe(est_xy, truth_xy, stamps),
        path_length_m=float(move.sum()),
        stationary_fraction=float(np.mean(move / np.maximum(dt, 1e-9) < 0.02)),
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('runs', nargs='+', type=Path)
    ap.add_argument('--out', type=Path, default=None)
    args = ap.parse_args()
    results = []
    for run in args.runs:
        r = score_run(run)
        results.append(r)
        print(f"{r['run']}: ATE(aligned) {r['ate_rmse_aligned_m']:.3f} m, "
              f"ATE(anchored) {r['ate_rmse_anchored_m']:.3f} m, max {r['ate_max_aligned_m']:.3f} m, "
              f"RPE1s {r['rpe_1s_rmse_m']:.3f} m, z {r['z_rmse_m']:.3f} m, path {r['path_length_m']:.1f} m")
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(results, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())