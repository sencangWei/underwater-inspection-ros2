"""Replay raw T2 inputs in recorder receipt order, with optional separate truth scoring."""

import argparse
import csv
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from t2_acoustic_inertial_shadow import load_rows, parse_pair, quat, stamp, vec
from t2_causal_xy import CausalXY, MAX_IMU_STEP, NS
from t2_delayed_map_xy import DelayedMapXY


IMU = "/bluerov2/imu"
ODOM = "/stage2_vio/okvis_odometry"
SONAR = "/stage2_acoustic/relative_xy"


def score(db, start, samples):
    """Read truth and native translations only after the candidate has run."""
    from nav_msgs.msg import Odometry

    truth = [m for _, m in load_rows(db, "/bluerov2/odometry", Odometry)]
    native = [m for _, m in load_rows(db, ODOM, Odometry)]
    if any(m.header.frame_id != "world_ned" for m in truth):
        raise ValueError("expected NED truth for offline scoring")
    t = np.array([s.tick for s in samples])

    def series(messages):
        ticks = np.array([stamp(m) for m in messages])
        if not np.all(np.diff(ticks) > 0) or not ticks[0] <= start <= t[-1] <= ticks[-1]:
            raise ValueError("missing trajectory scoring bracket")
        forward = Slerp(ticks - start, Rotation.from_quat(
            [quat(m.pose.pose.orientation) for m in messages]))(0.).apply([1., 0., 0.])
        raw = np.array([vec(m.pose.pose.position)[:2] for m in messages])
        xy = np.stack([np.interp(t, ticks, v) for v in raw.T], axis=1)
        return xy - xy[0], np.arctan2(forward[1], forward[0])

    goal, yaw_ned = series(truth)
    baseline, yaw_native = series(native)
    angle = yaw_ned + yaw_native
    c, s = np.cos(angle), np.sin(angle)
    native_to_ned = np.array([[c, s], [s, -c]])
    take = {"entire_capture": np.ones(len(t), dtype=bool),
            "first_22s": t <= start + 22 * NS,
            "fresh_acoustic_only": np.array([x.recent_acoustic for x in samples])}
    results = {}
    for label, positions in [
        ("native", baseline), ("imu_only", np.array([x.imu_only_position for x in samples])),
        ("causal_xy", np.array([x.position for x in samples])),
    ]:
        err = np.linalg.norm(positions @ native_to_ned.T - goal, axis=1)
        results[label] = {part: dict(samples=int(mask.sum()), rms_m=float(np.sqrt(np.mean(err[mask]**2))),
                                    last_error_m=float(err[mask][-1]))
                          for part, mask in take.items() if mask.any()}
    return results


def replay(db, start, end, record, *, estimator=CausalXY):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    types = {IMU: Imu, ODOM: Odometry, SONAR: String}
    rows = db.execute(
        "SELECT timestamp, topics.name, data FROM messages JOIN topics ON topics.id=messages.topic_id "
        "WHERE topics.name IN (?, ?, ?) ORDER BY timestamp, messages.id", tuple(types))
    engine = estimator(start, record)
    samples = []
    counts = dict.fromkeys(types, 0)
    for _, topic, payload in rows:
        counts[topic] += 1
        msg = deserialize_message(payload, types[topic])
        if topic == ODOM:
            if (msg.header.frame_id, msg.child_frame_id) != ("world", "world"):
                raise ValueError("expected the native SVIn2 parent/body frame")
            engine.feed_attitude(stamp(msg), quat(msg.pose.pose.orientation))
        elif topic == SONAR:
            engine.feed_pair(parse_pair(msg.data))
        else:
            if msg.header.frame_id != "bluerov2/imu":
                raise ValueError("expected co-located FRD IMU")
            tick = stamp(msg)
            if tick > end:
                break
            result = engine.feed_imu(tick, vec(msg.angular_velocity), vec(msg.linear_acceleration))
            if result is not None:
                samples.append(result)
    return samples, counts, engine.updates


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--evaluate-truth", action="store_true")
    p.add_argument("--delayed-map-xy", action="store_true",
                   help="evaluate bounded position corrections in the offline map branch")
    args = p.parse_args()
    events = [json.loads(line) for line in (args.capture / "pilot.jsonl").read_text().splitlines()]
    start = int(next(e["source_ns"] for e in events if e["event"] == "task_started"))
    release = int(next(e["source_ns"] for e in events if e["event"] == "support_release_requested"))
    end = int(next(e["source_ns"] for e in events if e["event"] == "task_finished"))
    if not 0 <= start - release <= 100_000_000:
        p.error("the candidate assumes a verified stationary release")
    bag, = (args.capture / "raw").glob("*.db3")
    failed = args.out.with_name(args.out.name + "_failed")
    if failed.exists():
        p.error("use a new evidence path and retain prior failed runs")
    args.out.mkdir(parents=True, exist_ok=False)
    with sqlite3.connect(bag.resolve().as_uri() + "?mode=ro", uri=True) as db:
        with (args.out / "acoustic_events.jsonl").open("x") as log:
            def record(event, **details):
                log.write(json.dumps(dict(event=event, **details), allow_nan=False) + "\n")
            samples, counts, updates = replay(db, start, end, record,
                                              estimator=DelayedMapXY if args.delayed_map_xy else CausalXY)
        fresh = [x for x in samples if x.recent_acoustic]
        result = dict(mode="receipt-order horizontal diagnostic, no ROS or control publication",
                      position_mode="delayed_map_xy" if args.delayed_map_xy else "continuous_diagnostic",
                      capture=str(args.capture.resolve()), truth_loaded=args.evaluate_truth,
                      task_s=(end - start) / NS, input_counts=counts, acoustic_updates=updates,
                      samples=len(samples), fresh_samples=len(fresh),
                      continuous_to_end=bool(samples and end - samples[-1].tick <= MAX_IMU_STEP),
                      unsupported_tail_s=(end - fresh[-1].tick) / NS if fresh else None)
        if args.evaluate_truth and result["continuous_to_end"]:
            result["score"] = score(db, start, samples)
    with (args.out / "xy.csv").open("x", newline="") as log:
        writer = csv.writer(log)
        writer.writerow(("source_ns", "native_x_m", "native_y_m", "native_vx_mps", "native_vy_mps",
                         "attitude_age_ns", "acoustic_age_ns", "recent_acoustic", "control_valid"))
        for s in samples:
            writer.writerow((s.tick, *s.position, *s.velocity, s.attitude_age, s.acoustic_age,
                             s.recent_acoustic, False))
    (args.out / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, indent=2))
    if not result["continuous_to_end"] or not fresh:
        args.out.rename(failed)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
