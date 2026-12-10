"""Validate the T2 causal horizontal candidate in real ROS 2 replay receipt order."""

import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import time

from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from replay_t2_causal_xy import IMU, ODOM, SONAR, quat, stamp, vec
import run_t2_window_replay as native
from t2_acoustic_inertial_shadow import parse_pair
from t2_causal_xy import CausalXY, MAX_IMU_STEP, NS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("out", type=Path)
    build = parser.add_mutually_exclusive_group()
    build.add_argument("--startup-build", type=Path, help="reproduce the original 24-frame startup probe")
    build.add_argument("--full-qr-sonar-shadow", type=Path,
                       help="use the frozen 20-frame QR attitude with native sonar disabled")
    args = parser.parse_args()
    source, out = args.capture.resolve(), args.out.resolve()
    events = [json.loads(line) for line in (source / "pilot.jsonl").read_text().splitlines()]
    start = int(next(e["source_ns"] for e in events if e["event"] == "task_started"))
    release = int(next(e["source_ns"] for e in events if e["event"] == "support_release_requested"))
    end = int(next(e["source_ns"] for e in events if e["event"] == "task_finished"))
    if not 0 <= start - release <= 100_000_000:
        parser.error("requires a supported stationary release")
    if args.full_qr_sonar_shadow:
        proof = json.loads(args.full_qr_sonar_shadow.read_text())
        if (proof.get("passed") is not True
                or proof.get("only_replaced_archive_members") != ["Map.cpp.o"]
                or proof.get("environment", {}).get("STAGE2_SQRT_FULL_TARGET_QR") != "1"):
            parser.error("requires a verified isolated full-target-QR build")
    if out.exists() or out.with_name(out.name + "_failed").exists():
        parser.error("use a new evidence path")
    out.mkdir(parents=True)
    snapshot = out / "config_snapshot"
    snapshot.mkdir()
    shutil.copy2(__file__, snapshot)
    if args.full_qr_sonar_shadow:
        shutil.copy2(args.full_qr_sonar_shadow, snapshot / "full-target-qr-build.json")
    for key in list(os.environ):
        if key.startswith("STAGE2_"):
            del os.environ[key]
    os.environ.update(native.SOURCE_PROFILE, ROS_DOMAIN_ID="223",
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(native.ROOT / "stage1/config/fastdds.xml"))
    if args.startup_build:
        native.PASS_ENV.update(STAGE2_VIO_FIXED_SEED="1", STAGE2_VIO_STARTUP_MODEL_GUARD="1")
    samples, arrivals, records = [], [], []
    engine = CausalXY(start, lambda kind, **row: records.append(dict(event=kind, **row)))

    def note(topic, tick):
        arrivals.append((topic, tick, time.monotonic_ns()))

    def attitude(msg):
        if (msg.header.frame_id, msg.child_frame_id) != ("world", "world"):
            raise ValueError("unexpected native attitude frame")
        tick = stamp(msg)
        note(ODOM, tick)
        engine.feed_attitude(tick, quat(msg.pose.pose.orientation))

    def motion(msg):
        if msg.header.frame_id != "bluerov2/imu":
            raise ValueError("unexpected IMU frame")
        tick = stamp(msg)
        if tick <= end:
            note(IMU, tick)
            sample = engine.feed_imu(tick, vec(msg.angular_velocity), vec(msg.linear_acceleration))
            if sample is not None:
                samples.append(sample)

    def acoustic(msg):
        p = parse_pair(msg.data)
        note(SONAR, p.available)
        engine.feed_pair(p)

    def setup(node):
        qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Imu, IMU, motion, qos)
        node.create_subscription(Odometry, ODOM, attitude, qos)
        node.create_subscription(String, SONAR, acoustic, 32)

    if args.full_qr_sonar_shadow:
        rc = native.replay(source, out / "native-replay", 20, relative_mode="off",
                           paired_marginals="full-target-qr", paired_sonar_ab=True,
                           paired_sha=proof["candidate_sha256"],
                           paired_binary=Path(proof["candidate"]).resolve(), observer_setup=setup)
    else:
        rc = native.replay(source, out / "native-replay", 24, solver_trace=True,
                           reprojection_build=args.startup_build, observer_setup=setup)
    for name, header, rows in [
        ("arrival.csv", ("topic", "source_ns", "observer_monotonic_receipt_ns"), arrivals),
        ("xy.csv", ("source_ns", "x_m", "y_m", "vx_mps", "vy_mps", "recent_acoustic", "control_valid",
                    "imu_only_x_m", "imu_only_y_m"),
         ((s.tick, *s.position, *s.velocity, s.recent_acoustic, False, *s.imu_only_position) for s in samples)),
    ]:
        with (out / name).open("x", newline="") as log:
            writer = csv.writer(log)
            writer.writerow(header)
            writer.writerows(rows)
    with (out / "acoustic_events.jsonl").open("x") as log:
        for event in records:
            log.write(json.dumps(event, allow_nan=False) + "\n")
    fresh = [s for s in samples if s.recent_acoustic]
    continuous = bool(samples and end - samples[-1].tick <= MAX_IMU_STEP)
    report = dict(passed=not rc and continuous and bool(fresh), native_replay_exit=rc,
                  continuous_to_end=continuous, samples=len(samples), fresh_samples=len(fresh),
                  accepted_acoustic=engine.updates, control_valid=False, truth_or_actuation_replayed=False,
                  native_sonar_factors_active=not bool(args.full_qr_sonar_shadow),
                  attitude_assumption="native orientation plus gyro, stationary supported release",
                  unsupported_tail_s=(end - fresh[-1].tick) / NS if fresh else None)
    (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        out.rename(out.with_name(out.name + "_failed"))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
