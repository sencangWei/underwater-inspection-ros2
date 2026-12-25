"""Check whether SVIn2 horizontal pose covariance matches recorded truth error.

This is the prerequisite check before any uncertainty-guided planner can trust
SVIn2 covariance. It is an offline diagnostic only and never feeds control.
"""

import argparse
import json
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from local_mapping_odom import source_ns

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'stage2'))
from covariance_calibration import (METADATA as CALIBRATION_METADATA,
                                    calibrate_pose_covariance)


TRUTH = '/bluerov2/odometry'
FEEDBACK = '/stage2/feedback/odometry'
CHI2_2_95 = 5.991464547107979
CHI2_1_95 = 3.841458820694124


def yaw(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2. * (q.y*q.y + q.z*q.z))


def read_odom(db, topic):
    tid = db.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
    if tid is None:
        raise ValueError(f'missing topic {topic}')
    rows = []
    for data, in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY id', (tid[0],)):
        msg = deserialize_message(data, Odometry)
        p = msg.pose.pose.position
        rows.append((source_ns(msg.header.stamp), p.x, p.y, p.z, yaw(msg),
                     np.asarray(msg.pose.covariance, dtype=float).reshape(6, 6)))
    return rows


def interp_truth(truth, stamps):
    t = truth[:, 0]
    return np.stack([np.interp(stamps, t, truth[:, i]) for i in range(1, 5)], axis=1)


def score_run(run):
    with sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri() + '?mode=ro', uri=True) as db:
        truth = np.asarray([row[:5] for row in read_odom(db, TRUTH)], dtype=float)
        feedback = read_odom(db, FEEDBACK)
    if len(truth) < 2 or len(feedback) < 2:
        raise ValueError('insufficient odometry samples')
    if not np.all(np.diff(truth[:, 0]) > 0):
        raise ValueError('non-monotonic truth clock')
    # Use feedback samples that have positive-definite horizontal covariance.
    stamps, pos, yaw_fb, covs, yaw_vars, full_covs = [], [], [], [], [], []
    for stamp, x, y, z, yaw_value, cov in feedback:
        c = cov[np.ix_([0, 1], [0, 1])]
        if (np.isfinite(c).all() and np.all(np.diag(c) > 0)
                and np.linalg.eigvalsh(c).min() > 0 and np.isfinite(cov[5, 5]) and cov[5, 5] > 0):
            stamps.append(stamp)
            pos.append((x, y))
            yaw_fb.append(yaw_value)
            covs.append(c)
            yaw_vars.append(cov[5, 5])
            full_covs.append(cov)
    if len(stamps) < 10:
        raise ValueError('insufficient valid covariance samples')
    stamps = np.asarray(stamps, dtype=float)
    pos = np.asarray(pos, dtype=float)
    yaw_fb = np.asarray(yaw_fb, dtype=float)
    covs = np.asarray(covs, dtype=float)
    yaw_var = np.asarray(yaw_vars, dtype=float)

    # Anchor truth to the same local NED frame as the feedback contract:
    # origin at the first valid feedback time, x along initial body forward.
    anchor = interp_truth(truth, stamps[:1])[0]
    yaw0 = anchor[3]
    truth_rows = interp_truth(truth, stamps)
    dx = truth_rows[:, 0] - anchor[0]
    dy = truth_rows[:, 1] - anchor[1]
    cy, sy = math.cos(yaw0), math.sin(yaw0)
    truth_local = np.column_stack((cy*dx + sy*dy, -sy*dx + cy*dy))
    error = pos - truth_local
    nees = np.empty(len(stamps))
    calibrated_nees = np.empty(len(stamps))
    calibrated_covs = []
    elapsed = (stamps - stamps[0]) / 1e9
    for i, (e, c, cov_full) in enumerate(zip(error, covs, full_covs)):
        nees[i] = float(e @ np.linalg.solve(c, e))
        cal = calibrate_pose_covariance(cov_full, elapsed[i])
        cal_xy = cal[np.ix_([0, 1], [0, 1])]
        calibrated_covs.append(cal_xy)
        calibrated_nees[i] = float(e @ np.linalg.solve(cal_xy, e))
    calibrated_covs = np.asarray(calibrated_covs)
    # Yaw covariance is index 5 in the same local frame.
    truth_yaw_local = truth_rows[:, 3] - yaw0
    yaw_err = np.angle(np.exp(1j * (yaw_fb - truth_yaw_local)))
    yaw_nees = (yaw_err ** 2) / yaw_var
    calibrated_yaw_var = []
    for i, cov_full in enumerate(full_covs):
        cal = calibrate_pose_covariance(cov_full, elapsed[i])
        calibrated_yaw_var.append(cal[5, 5])
    calibrated_yaw_nees = (yaw_err ** 2) / np.asarray(calibrated_yaw_var)

    result = dict(
        run=run.name,
        samples=len(stamps),
        span_s=float((stamps[-1] - stamps[0]) / 1e9),
        xy=dict(
            error_rmse_m=float(np.sqrt(np.mean(error**2))),
            error_rmse_detrended_m=float(np.sqrt(np.mean((error - error.mean(0))**2))),
            error_mean_m=[float(x) for x in np.mean(error, axis=0)],
            mean_predicted_std_m=float(np.mean(np.sqrt(np.trace(covs, axis1=1, axis2=2)))),
            variance_inflation_needed=float((np.mean(error**2) /
                (np.mean(np.trace(covs, axis1=1, axis2=2)) / 2.))),
            nees_mean=float(np.mean(nees)),
            nees_median=float(np.median(nees)),
            nees_p95=float(np.percentile(nees, 95)),
            nees_max=float(np.max(nees)),
            chi2_95_coverage=float(np.mean(nees <= CHI2_2_95)),
            normalized_component_rms=float(np.sqrt(np.mean(error**2 / (np.diagonal(covs, axis1=1, axis2=2) + 1e-30)))),
        ),
        calibrated=dict(
            xy=dict(
                mean_predicted_std_m=float(np.mean(np.sqrt(np.trace(calibrated_covs, axis1=1, axis2=2)))),
                nees_mean=float(np.mean(calibrated_nees)),
                nees_median=float(np.median(calibrated_nees)),
                nees_p95=float(np.percentile(calibrated_nees, 95)),
                chi2_95_coverage=float(np.mean(calibrated_nees <= CHI2_2_95)),
            ),
            yaw=dict(
                mean_predicted_std_deg=float(np.degrees(np.mean(np.sqrt(calibrated_yaw_var)))),
                nees_mean=float(np.mean(calibrated_yaw_nees)),
                chi2_95_coverage=float(np.mean(calibrated_yaw_nees <= CHI2_1_95)),
            ),
            metadata=CALIBRATION_METADATA,
        ),
        yaw=dict(
            error_rms_deg=float(np.degrees(np.sqrt(np.mean(yaw_err**2)))),
            mean_predicted_std_deg=float(np.degrees(np.mean(np.sqrt(yaw_var)))),
            nees_mean=float(np.mean(yaw_nees)),
            chi2_95_coverage=float(np.mean(yaw_nees <= CHI2_1_95)),
        ),
        interpretation=dict(
            xy_expected_nees=2.0,
            yaw_expected_nees=1.0,
            note='NEES mean 2 (xy) / 1 (yaw) means calibrated; too large means overconfident covariance; too small means conservative.'
        ),
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    results = [score_run(run) for run in args.runs]
    text = json.dumps(results, indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
