"""Read-only, no-publisher T2 XY shadow. Never feed its output to flight control."""

import argparse
import csv
import json
from pathlib import Path
import re
import sqlite3
import sys

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "stage2"))
from acoustic_xy_guard import heading, parse_pair


NS = 1_000_000_000
MAX_IMU_STEP = 40_000_000
MAX_ARCHIVE_ANCHOR_AGE = 300_000_000
MAX_ACOUSTIC_AGE = 3_500_000_000


def ordered(stamps, label):
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError(f"missing, duplicate or regressed {label} timestamps")


def attitude_samples(ticks, arrivals, gyro, native_ticks, native_arrivals, native_q):
    """Only use anchors already received; advance each over the raw gyro prefix."""
    ordered(ticks, "IMU source")
    ordered(arrivals, "IMU arrival")
    ordered(native_ticks, "native source")
    ordered(native_arrivals, "native arrival")
    out = {}
    native_rot = Rotation.from_quat(native_q)
    for k, t in enumerate(ticks):
        j = np.searchsorted(native_arrivals, arrivals[k], side="right") - 1
        if j < 0:
            continue
        age = t - native_ticks[j]
        if not 0 <= age <= MAX_ARCHIVE_ANCHOR_AGE:
            continue
        left = np.searchsorted(ticks, native_ticks[j], side="right")
        if left == 0:
            continue
        edge = np.r_[native_ticks[j], ticks[left:k + 1]]
        delta = np.diff(edge)
        if np.any(delta > MAX_IMU_STEP):
            continue
        prev_w = gyro[left - 1]
        rot = native_rot[j]
        for seconds, w in zip(delta / NS, gyro[left:k + 1]):
            rot = rot * Rotation.from_rotvec((prev_w + w) * (.5 * seconds))
            prev_w = w
        out[k] = (rot, int(age))
    return out


def continuous_shadow(start, ticks, xy_acc, corrections):
    """Fit v0/acceleration errors from completed relative observations only."""
    ordered(ticks, "propagation source")
    if not 0 <= ticks[0] - start <= MAX_IMU_STEP or np.any(np.diff(ticks) > MAX_IMU_STEP):
        raise ValueError("unbridged gap in causal attitude/IMU history")
    if not np.isfinite(xy_acc).all():
        raise ValueError("nonfinite acceleration")
    t = (ticks - start) / NS
    vel = cumulative_trapezoid(xy_acc, t, axis=0, initial=0)
    base = cumulative_trapezoid(vel, t, axis=0, initial=0)
    dt = (ticks - ticks[0]) / NS
    v_add = np.zeros_like(base)
    rows = []
    last_support = 0
    for receipt_stamp, pair, rot in corrections:
        if pair.reference < ticks[0]:
            continue  # not enough post-release motion history
        if not (
            pair.first > last_support
            and pair.available <= receipt_stamp
            and 0 < pair.moving - pair.reference <= 2_500_000_000
            and receipt_stamp <= pair.moving + 2 * NS
            and np.linalg.norm(pair.body_xy) <= 2.
        ):
            continue
        j = np.searchsorted(ticks, receipt_stamp)
        if j == len(ticks) or pair.moving > ticks[j]:
            continue
        # Native world is right handed, +z up. The sensor FRD +y is to
        # the right of its +x heading, hence the minus sign in world y.
        forward = heading(rot.as_quat())
        right = np.array([forward[1], -forward[0]])
        ref, mov = (np.array([pair.reference, pair.moving]) - start) / NS
        z = forward * pair.body_xy[0] + right * pair.body_xy[1]
        history = np.array([np.interp(mov, t[:j + 1], col[:j + 1]) - np.interp(ref, t[:j + 1], col[:j + 1])
                            for col in base.T])
        rows.append((ref, mov, z - history, ticks[j], pair.moving))
        last_support = pair.last
        A = np.array([[v - u, (v * v - u * u) / 2.] for u, v, *_ in rows])
        b = np.array([residual for _, _, residual, *_ in rows])
        corr = np.linalg.solve(A.T @ A / .08**2 + np.diag([1. / .06**2, 1. / .02**2]),
                               A.T @ b / .08**2)
        v_add[j:] = corr[0] + t[j:, None] * corr[1]
    # Integrate velocity with left-hand sampling: a new acoustic update
    # cannot change the position at an earlier source tick.
    shadow = np.r_[np.zeros((1, 2)), np.cumsum((vel[:-1] + v_add[:-1]) * np.diff(dt)[:, None], axis=0)]
    observations = np.array([row[3] for row in rows], dtype=np.int64)
    age = np.full(len(ticks), -1, dtype=np.int64)
    ready = np.searchsorted(observations, ticks, side="right")
    for i in np.flatnonzero(ready):
        age[i] = ticks[i] - rows[ready[i] - 1][4]
    quality = np.where((ready >= 2) & (age <= MAX_ACOUSTIC_AGE), "offline_supported", "unknown")
    return shadow, base, quality, rows


def load_rows(conn, topic, msg):
    from rclpy.serialization import deserialize_message
    return [(arrival, deserialize_message(data, msg)) for arrival, data in conn.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) "
        "ORDER BY timestamp,id", (topic,))]


def vec(v):
    return [v.x, v.y, v.z]


def quat(v):
    return [v.x, v.y, v.z, v.w]


def stamp(m):
    return m.header.stamp.sec * NS + m.header.stamp.nanosec


def evaluate(conn, start, ticks, shadow, base, native):
    """Score only on request, after estimator exit. Truth never enters it."""
    from nav_msgs.msg import Odometry
    from scipy.spatial.transform import Slerp

    truth = load_rows(conn, "/bluerov2/odometry", Odometry)
    truth_t = np.array([stamp(m) for _, m in truth])
    ordered(truth_t, "truth source")
    true_front = Slerp(truth_t.astype(float), Rotation.from_quat(
        [quat(m.pose.pose.orientation) for _, m in truth]))(float(start)).apply([1., 0., 0.])
    nt = [stamp(m) for _, m in native]
    native_front = Slerp(np.array(nt, dtype=float), Rotation.from_quat(
        [quat(m.pose.pose.orientation) for _, m in native]))(float(start)).apply([1., 0., 0.])
    theta = np.arctan2(true_front[1], true_front[0]) + np.arctan2(native_front[1], native_front[0])
    align = np.array([[np.cos(theta), np.sin(theta)], [np.sin(theta), -np.cos(theta)]])
    interp = lambda x, t, data: np.stack([np.interp(x, t, col) for col in np.asarray(data).T], axis=-1)
    ref = interp(ticks, truth_t, [vec(m.pose.pose.position)[:2] for _, m in truth])
    ref -= ref[0]
    estimated = interp(ticks, nt, [vec(m.pose.pose.position)[:2] for _, m in native])
    estimated -= estimated[0]
    out = {}
    for label, p in (("native", estimated), ("imu_only", base), ("shadow", shadow)):
        delta = p @ align.T - ref
        out[label] = {}
        for s in (22, 38):
            k = ticks <= start + s * NS
            if k.any():
                out[label][str(s)] = {"rms_m": float(np.sqrt(np.mean(np.sum(delta[k]**2, axis=1)))),
                                       "last_error_ne_m": delta[k][-1].tolist()}
    return out


def main():
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--evaluate-truth", action="store_true")
    a = p.parse_args()
    events = [json.loads(line) for line in (a.capture / "pilot.jsonl").read_text().splitlines()]
    start = int(next(e["source_ns"] for e in events if e["event"] == "task_started"))
    release = int(next(e["source_ns"] for e in events if e["event"] == "support_release_requested"))
    if not 0 <= start - release <= 100_000_000:
        p.error("requires verified supported launch and a release adjacent to the task start")
    end = int(next(e["source_ns"] for e in events if e["event"] == "task_finished"))
    bag, = (a.capture / "raw").glob("*.db3")
    with sqlite3.connect(bag.resolve().as_uri() + "?mode=ro", uri=True) as conn:
        imu = load_rows(conn, "/bluerov2/imu", Imu)
        native = load_rows(conn, "/stage2_vio/okvis_odometry", Odometry)
        sonar = load_rows(conn, "/stage2_acoustic/relative_xy", String)
        if (any(m.header.frame_id != "bluerov2/imu" for _, m in imu)
                or any(m.header.frame_id != "world" for _, m in native)):
            p.error("archive did not use the expected colocated FRD/OKVIS native frames")
        stamps = np.array([stamp(m) for _, m in imu])
        arrivals = np.array([w for w, _ in imu])
        q = attitude_samples(stamps, arrivals, np.array([vec(m.angular_velocity) for _, m in imu]),
                             np.array([stamp(m) for _, m in native]), np.array([w for w, _ in native]),
                             np.array([quat(m.pose.pose.orientation) for _, m in native]))
        selected = [i for i in q if start <= stamps[i] <= end]
        t = stamps[selected]
        if not selected or end - t[-1] > MAX_IMU_STEP:
            p.error("no causal attitude coverage through task end")
        xy = np.array([q[i][0].apply(vec(imu[i][1].linear_acceleration))[:2] for i in selected])
        attached = {}
        for text in re.findall(r"\[STAGE2_RELATIVE_XY_POST\] ([^\n]+)", (a.capture / "run.log").read_text()):
            d = dict(word.split("=", 1) for word in text.split())
            attached[(int(d["reference_ns"]), int(d["moving_ns"]))] = int(d["frame_ns"])
        pairs = []
        for wall, m in sonar:
            pair = parse_pair(m.data)
            at = attached.get((pair.reference, pair.moving))
            j = np.searchsorted(arrivals, wall)
            r = np.searchsorted(stamps, pair.reference, side="right") - 1
            if at is None or j == len(stamps) or r not in q:
                continue
            pairs.append((max(at, pair.available, stamps[j]), pair, q[r][0]))
        x, base, quality, rows = continuous_shadow(start, t, xy, pairs)
        result = {"mode": "offline_shadow_no_publish_no_control", "accepted_factors": len(rows),
                  "samples": len(t), "supported_shadow_samples": int(np.sum(quality == "offline_supported")),
                  "native_attitude_age_ms_p95": float(np.percentile([q[i][1] for i in selected], 95) / 1e6),
                  "unknown_final_s": None if not np.any(quality == "offline_supported") else
                  float((t[-1] - t[np.flatnonzero(quality == "offline_supported")[-1]]) / NS)}
        if a.evaluate_truth:
            result["truth_offline_scoring_only"] = evaluate(conn, start, t, x, base, native)
    a.out.mkdir(parents=True, exist_ok=False)
    (a.out / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    with (a.out / "shadow_xy.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(("source_ns", "native_x_m", "native_y_m", "shadow_quality_not_control"))
        writer.writerows(zip(t.tolist(), x[:, 0], x[:, 1], quality))
    print(json.dumps(result, indent=2), flush=True)


if __name__ == "__main__":
    main()
