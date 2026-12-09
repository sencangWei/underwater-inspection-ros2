#!/usr/bin/env python3
"""Run the real SVIn ROS2 vision/IMU node with a sensor-only, timed B0 bag."""

import argparse
from contextlib import ExitStack, closing
import csv
import json
import math
import os
import hashlib
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure, LaserScan


CAMERAS = ("/bluerov2/stereo/left/image_color", "/bluerov2/stereo/right/image_color")
IMU = "/bluerov2/imu"
PRESSURE = "/bluerov2/pressure"
SONAR = "/bluerov2/msis/last_beam"
INPUTS = (*CAMERAS, "/bluerov2/stereo/left/camera_info", "/bluerov2/stereo/right/camera_info",
          IMU, PRESSURE, SONAR, "/clock")
FORBIDDEN = ("/bluerov2/odometry", "/bluerov2/cmd_pose", "/bluerov2/cmd_vel", "/bluerov2/setpoint/pwm")
ODOM = "/stage2_vio/okvis_odometry"
RELATIVE_TOPIC = "/stage2_acoustic/relative_xy"
DYNAMIC_TOPIC = "/stage2_startup/dynamic_seed"
NS = 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def stop(process):
    if process.poll() is None:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            try:
                return process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                continue
    return process.wait()


def audit_depth_factors(bag, log, rho, gravity):
    values = {}
    for db in bag.glob("*.db3"):
        with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
            for blob, in conn.execute("SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id "
                                      "WHERE t.name=? AND t.type=?", (PRESSURE, "sensor_msgs/msg/FluidPressure")):
                pressure = deserialize_message(blob, FluidPressure)
                if math.isfinite(pressure.fluid_pressure) and pressure.fluid_pressure > 0:
                    values[stamp_ns(pressure.header.stamp)] = pressure.fluid_pressure / (rho * gravity)
    seen = set()
    factors = []
    for state, first, last, count, mean in re.findall(
            r"\[STAGE2_DEPTH_FACTOR\] frame_ns=(\d+) first_ns=(\d+) last_ns=(\d+) count=(\d+) mean_m=([\d.eE+-]+)", log):
        frame, start, stop_ns, n = map(int, (state, first, last, count))
        member_ticks = {t for t in values if start <= t <= stop_ns}
        depth = float(mean)
        matched = bool(member_ticks) and n == len(member_ticks) and start in member_ticks and stop_ns <= frame
        if matched:
            matched = (stop_ns in member_ticks and not (member_ticks & seen) and
                       math.isclose(depth, sum(values[t] for t in member_ticks)/n, abs_tol=1e-5))
        seen |= member_ticks
        factors.append({"frame_ns": frame, "first_sample_ns": start, "last_sample_ns": stop_ns,
                        "sample_count": n, "mean_depth_m": depth, "matches_source_bag": matched})
    return factors


def audit_sonar_factors(bag, log):
    beams = {}
    for db in sorted(bag.glob("*.db3")):
        with closing(sqlite3.connect(db.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
            for blob, in conn.execute(
                "SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id "
                "WHERE t.name=? AND t.type=?", (SONAR, "sensor_msgs/msg/LaserScan")
            ):
                msg = deserialize_message(blob, LaserScan)
                beams[stamp_ns(msg.header.stamp)] = msg

    valid = []
    candidates = {}
    statuses = {}
    for stamp, status, index, distance, heading in re.findall(
        r"\[SVIN_SONAR_INPUT\] stamp_ns=(\d+) status=(\w+)"
        r"(?: index=(\d+) range_m=(\S+) heading_rad=(\S+))?", log
    ):
        tick = int(stamp)
        statuses[status] = statuses.get(status, 0) + 1
        if status != "accepted_candidate_only":
            continue
        msg = beams.get(tick)
        good = (msg is not None and msg.header.frame_id == "bluerov2/msis" and tick not in candidates and
                bool(index) and int(index) < len(msg.ranges) and
                float(distance) == msg.ranges[int(index)] and float(heading) == msg.angle_min)
        valid.append(good)
        if good:
            candidates[tick] = (float(distance), float(heading))

    windows = {
        int(frame): dict(begin_ns=int(begin), candidates=int(count), timestamp_rejections_total=int(rejected),
                         buffer_overflows_total=int(overflow))
        for begin, frame, count, rejected, overflow in re.findall(
            r"\[STAGE2_SONAR_WINDOW\] begin_ns=(\d+) frame_ns=(\d+) candidate_count=(\d+)"
            r" timestamp_rejections_total=(\d+) buffer_overflows_total=(\d+)", log
        )
    }
    assoc = {}
    for status in re.findall(r"\[STAGE2_SONAR_ASSOC\] frame_ns=\d+ beam_ns=\d+ status=(\w+)", log):
        assoc[status] = assoc.get(status, 0) + 1
    factors, used = [], set()
    for frame, beam, distance, heading, landmark, origin_delta in re.findall(
        r"\[STAGE2_SONAR_FACTOR\] frame_ns=(\d+) beam_ns=(\d+) range_m=(\S+) heading_rad=(\S+)"
        r" landmark_id=(\d+) beam_origin_delta_m=(\S+)", log
    ):
        t, sample = int(frame), int(beam)
        window = windows.get(t)
        value = candidates.get(sample)
        delta = float(origin_delta)
        matched = bool(window is not None and window["candidates"] > 0 and value and sample not in used and
                       window["begin_ns"] < sample <= t and math.isfinite(delta) and delta >= 0 and
                       math.isclose(float(distance), value[0], abs_tol=5e-5) and
                       math.isclose(float(heading), value[1], abs_tol=5e-5))
        factors.append(dict(frame_ns=t, beam_ns=sample, landmark_id=int(landmark),
                            range_m=float(distance), heading_rad=float(heading),
                            beam_origin_delta_m=delta, matches_source_and_window=matched))
        used.add(sample)
    return dict(source_beams=len(beams), input_status_counts=statuses, candidate_sources_match=all(valid),
                association_status_counts=assoc, windows=windows, factors=factors)


def run(bag, config, out, depth_rho=None, depth_gravity=None, omit_pressure=False, sonar=False, omit_sonar=False,
        expect_uninitialized=False, ping360_calibration=None, live_seed_boot_ns=None, estimator_binary=None):
    if estimator_binary is None:
        package = Path(subprocess.check_output(["ros2", "pkg", "prefix", "okvis_ros"], text=True).strip())
        if not (package / "lib/okvis_ros/okvis_node").is_file():
            raise RuntimeError(f"actual okvis_node executable missing from {package}")
        binary = package / "lib/okvis_ros/okvis_node"
        command = ["ros2", "run", "okvis_ros", "okvis_node"]
    else:
        binary = estimator_binary.resolve(strict=True)
        package = binary.parents[2]
        command = [str(binary)]
    out.mkdir(parents=True, exist_ok=False)
    estimator = [*command, "--ros-args",
                 "-p", f"config_filename:={config.resolve()}", "-p", "use_sim_time:=true",
                 "-p", "synchronized_compressed_images:=false", "-r", "__ns:=/stage2_vio",
                 "-r", f"camera0:={CAMERAS[0]}", "-r", f"camera1:={CAMERAS[1]}", "-r", f"imu:={IMU}"]
    required_inputs = (*CAMERAS, IMU)
    scope = "optimized VIO output only"
    if depth_rho is not None:
        scope = "optimized VIO + simulation depth; sonar disabled"
        estimator += ["-p", "depth_pressure_model:=stonefish_gauge", "-p", "depth_pressure_frame:=bluerov2/pressure",
                      "-p", f"depth_water_density_kg_m3:={depth_rho}", "-p", f"depth_gravity_m_s2:={depth_gravity}",
                      "-p", "depth_pressure_trace:=true"]
        required_inputs += (PRESSURE,)
    if sonar:
        estimator += ["-p", "sonar_beam_model:=stonefish_msis_b0", "-p", "sonar_beam_frame:=bluerov2/msis",
                      "-p", "sonar_beam_threshold_u8:=18", "-p", "sonar_beam_near_limit_m:=8.0",
                      "-p", "sonar_beam_min_run:=3", "-p", "sonar_beam_trace:=true"]
        required_inputs += (SONAR,)
        scope = "optimized VIO + experimental simulated MSIS" + (" + simulation depth" if depth_rho else "")
    inputs = [t for t in INPUTS if not ((omit_pressure and t == PRESSURE) or (omit_sonar and t == SONAR))]
    player = ["ros2", "bag", "play", str(bag.resolve()), "--disable-keyboard-controls", "--topics", *inputs]
    live = live_seed_boot_ns is not None
    startup_command = None
    if live:
        required_inputs += (DYNAMIC_TOPIC,)
        startup_command = [sys.executable, str(Path(__file__).with_name("dynamic_start_stream.py")),
                           str(config.resolve()), str((out/"startup.jsonl").resolve()),
                           "--boot-ns", str(live_seed_boot_ns)]
        scope += " + online dynamic startup experiment"
    front_command = None
    if ping360_calibration is not None:
        if not live:
            required_inputs += (RELATIVE_TOPIC,)
        front_command = [sys.executable, str(Path(__file__).with_name("ping360_stream.py")),
                         str(ping360_calibration.resolve()), str((out/"frontend.jsonl").resolve())]
        scope += " + streamed MSIS corroboration" if live else " + streamed horizontal MSIS experiment"
    command = {"estimator": estimator, "player": player,
        "domain": os.environ["ROS_DOMAIN_ID"], "estimator_install": str(package),
        "estimator_executable": str(binary), "scope": scope, "pressure_omitted": omit_pressure, "sonar_omitted": omit_sonar,
        "startup_mode": os.environ.get("STAGE2_VIO_STARTUP_MODE"),
        "expect_uninitialized": expect_uninitialized,
        "joint_sonar_factor": os.environ.get("STAGE2_JOINT_SONAR_RANGE") == "1",
        "estimator_binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest()}
    dynamic_packet = os.environ.get("STAGE2_DYNAMIC_REPLAY_SEED")
    if dynamic_packet:
        command["dynamic_replay_seed_sha256"] = hashlib.sha256(Path(dynamic_packet).read_bytes()).hexdigest()
        command["dynamic_replay_binary_sha256"] = hashlib.sha256(binary.read_bytes()).hexdigest()
    if live:
        command.update(startup_frontend=startup_command, startup_sonar_publisher=bool(front_command),
                       runtime_seed_source="live_ros_topic", startup_boot_ns=live_seed_boot_ns,
                       estimator_binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                       config_sha256=hashlib.sha256(config.read_bytes()).hexdigest())
    if "STAGE2_RELATIVE_XY_MODE" in os.environ:
        def digest(path):
            with path.open("rb") as handle:
                checksum = hashlib.sha256()
                for block in iter(lambda: handle.read(1024 * 1024), b""):
                    checksum.update(block)
                return checksum.hexdigest()

        manifest = os.environ.get("STAGE2_RELATIVE_XY_MANIFEST")
        command.update(relative_xy_mode=os.environ["STAGE2_RELATIVE_XY_MODE"],
                       relative_xy_manifest_sha256=digest(Path(manifest)) if manifest else None,
                       config_sha256=digest(config),
                       estimator_binary_sha256=digest(binary))
    if front_command:
        command.update(frontend=front_command, relative_xy_source="live_ros_topic")
    (out / "command.json").write_text(json.dumps(command, indent=2)+"\n")

    poses, ticks, failures = [], [], []
    dynamic_velocities = []
    clean_graph = True
    pubs = {}
    input_endpoints = {name: {} for name in required_inputs}
    expected = ("/stage2_vio", "okvis_node")
    rclpy.init()
    observer = rclpy.create_node("b0_vio_smoke_audit")

    def receive(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        poses.append((stamp_ns(msg.header.stamp), msg.header.frame_id, msg.child_frame_id,
                      p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        if dynamic_packet or live:
            v = msg.twist.twist.linear
            dynamic_velocities.append((stamp_ns(msg.header.stamp), msg.child_frame_id, v.x, v.y, v.z))

    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    observer.create_subscription(Odometry, ODOM, receive, qos)
    observer.create_subscription(Clock, "/clock", lambda msg: ticks.append(stamp_ns(msg.clock)), qos)

    def watch():
        nonlocal clean_graph
        rclpy.spin_once(observer, timeout_sec=0.04)
        if (any(observer.count_publishers(t) for t in FORBIDDEN) or observer.count_publishers("/clock") > 1 or
                (omit_pressure and observer.count_publishers(PRESSURE)) or
                (omit_sonar and observer.count_publishers(SONAR)) or
                (front_command and observer.count_publishers(RELATIVE_TOPIC) > 1) or
                (live and (observer.count_publishers(DYNAMIC_TOPIC) > 1 or
                           observer.count_publishers(RELATIVE_TOPIC) > int(bool(front_command))))):
            clean_graph = False
            raise RuntimeError("unexpected truth/control publisher or second /clock source")
        for p in observer.get_publishers_info_by_topic(ODOM):
            # DDS can expose the endpoint before its node name is discovered.
            # Keep that identity until it resolves, never ignore an extra GID.
            gid = bytes(p.endpoint_gid).hex()
            pubs.setdefault(gid, set()).add((p.node_namespace, p.node_name))
        for topic, endpoints in input_endpoints.items():
            for sub in observer.get_subscriptions_info_by_topic(topic):
                gid = bytes(sub.endpoint_gid).hex()
                endpoints.setdefault(gid, set()).add((sub.node_namespace, sub.node_name))

    p = q = front = startup = None
    playback_rc = None
    with ExitStack() as logs:
        solver_log = logs.enter_context((out / "node.log").open("w"))
        player_log = logs.enter_context((out / "player.log").open("w"))
        try:
            env = dict(os.environ)
            if depth_rho is not None:
                env["STAGE2_DEPTH_FACTOR_TRACE"] = "1"
            if sonar:
                env["STAGE2_SONAR_FACTOR_TRACE"] = "1"
            p = subprocess.Popen(estimator, stdout=solver_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
            if startup_command:
                startup_log = logs.enter_context((out / "startup.log").open("w"))
                startup = subprocess.Popen(startup_command, stdout=startup_log, stderr=subprocess.STDOUT,
                                           start_new_session=True)
            if front_command:
                front_log = logs.enter_context((out / "frontend.log").open("w"))
                front = subprocess.Popen(front_command, stdout=front_log, stderr=subprocess.STDOUT,
                                         start_new_session=True)

            def frontend_ready():
                if not front_command:
                    return True
                return (observer.count_publishers(RELATIVE_TOPIC) == 1 and
                        all(any(sub.node_name == "stage2_ping360_stream"
                                for sub in observer.get_subscriptions_info_by_topic(topic))
                            for topic in (SONAR, IMU, PRESSURE, "/clock")))

            def startup_ready():
                return not live or (observer.count_publishers(DYNAMIC_TOPIC) == 1 and
                    all(any(sub.node_name == "stage2_dynamic_startup"
                            for sub in observer.get_subscriptions_info_by_topic(topic))
                        for topic in (*INPUTS[:4], IMU, "/clock", RELATIVE_TOPIC)))

            def check_children():
                for name, proc in (("estimator", p), ("stream front end", front), ("startup front end", startup)):
                    if proc is not None and proc.poll() is not None:
                        raise RuntimeError(f"{name} exited ({proc.returncode})")

            deadline = time.monotonic() + 18
            while True:
                check_children()
                watch()
                if (all(observer.count_subscribers(topic) and any(expected in names for names in endpoints.values())
                        for topic, endpoints in input_endpoints.items()) and frontend_ready() and startup_ready()):
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError("could not discover all required estimator input subscribers")
            q = subprocess.Popen(player, stdout=player_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 45
            while q.poll() is None:
                watch()
                check_children()
                if time.monotonic() > deadline:
                    raise RuntimeError("B0 playback exceeded bounded run time")
            playback_rc = q.returncode
            if playback_rc:
                failures.append(f"bag player returned {playback_rc}")
            end = time.monotonic() + 3
            while time.monotonic() < end and p.poll() is None:
                watch()
            for name, proc in (("stream front end", front), ("startup front end", startup)):
                if proc is not None and proc.poll() is not None:
                    failures.append(f"{name} exited during drain ({proc.returncode})")
            if p.poll() not in (None, 0):
                failures.append(f"estimator exited during drain ({p.returncode})")
        except (OSError, RuntimeError) as error:
            failures.append(str(error))
        finally:
            if q is not None:
                stop(q)
            for name, proc in (("stream front end", front), ("startup front end", startup)):
                if proc is not None:
                    rc = stop(proc)
                    if rc:
                        failures.append(f"{name} exited after cleanup ({rc})")
            solver_rc = stop(p) if p is not None else None
            observer.destroy_node()
            rclpy.try_shutdown()

    if not ticks or any(a > b for a, b in zip(ticks, ticks[1:])):
        failures.append("no valid monotonic playback clock observed")
    node_log = (out / "node.log").read_text(errors="replace")
    if expect_uninitialized:
        if poses or "[STAGE2_STARTUP] not_ready reason=" not in node_log or (
                "[STAGE2_STARTUP] initialized_from_supported_stationary" in node_log):
            failures.append("startup did not explicitly refuse without publishing poses")
        if live and ("[STAGE2_STARTUP] not_ready reason=dynamic_live_waiting_for_seed" not in node_log
                     or "[STAGE2_STARTUP] initialized_from_dynamic_live" in node_log):
            failures.append("expected a native live-seed refusal")
    elif live and "[STAGE2_STARTUP] initialized_from_dynamic_live" not in node_log:
        failures.append("native live seed did not initialize")
    elif len(poses) < 3:
        failures.append("fewer than three optimized poses")
    if any(a[0] >= b[0] for a, b in zip(poses, poses[1:])):
        failures.append("optimized pose stamps are not strictly increasing")
    if any(not all(map(math.isfinite, row[3:])) for row in poses):
        failures.append("nonfinite optimized pose")
    if ticks and any(not (ticks[0] - 30_000_000 <= row[0] <= ticks[-1] + 30_000_000) for row in poses):
        failures.append("optimized pose stamp outside the replay epoch")
    unknown = ("_NODE_NAMESPACE_UNKNOWN_", "_NODE_NAME_UNKNOWN_")
    if poses and (len(pubs) != 1 or any(names - {unknown} != {expected} for names in pubs.values())):
        failures.append("output was not isolated to one estimator publisher")
    factors = []
    if depth_rho is not None:
        factors = audit_depth_factors(bag, node_log, depth_rho, depth_gravity)
        if (omit_pressure or expect_uninitialized) and factors:
            failures.append("depth residuals appeared despite omitted pressure or uninitialized estimator")
        if not omit_pressure and not expect_uninitialized and (
                not factors or not all(f["matches_source_bag"] for f in factors)):
            failures.append("no independently verified pressure-derived residuals, or invalid/reused depth data")
        (out / "depth-factors.json").write_text(json.dumps(factors, indent=2)+"\n")
    sonar_audit = {}
    if sonar:
        sonar_audit = audit_sonar_factors(bag, (out / "node.log").read_text(errors="replace"))
        measured = sonar_audit["factors"]
        windows = sonar_audit["windows"]
        received = sonar_audit["input_status_counts"]
        if not windows or not any(w["candidates"] == 0 for w in windows.values()):
            failures.append("no successfully added sonar-enabled states in empty beam windows")
        if omit_sonar and (measured or received or any(w["candidates"] for w in windows.values())):
            failures.append("sonar received data or added a factor despite omitted sonar")
        if not omit_sonar and (not measured or not all(f["matches_source_and_window"] for f in measured)
                               or not sonar_audit["candidate_sources_match"]):
            failures.append("no sonar factors independently matched to the raw bag and state window, or invalid factors")
        (out / "sonar-factors.json").write_text(json.dumps(sonar_audit, indent=2)+"\n")
    result = {"passed": not failures, "scope": scope, "issues": failures,
              "expected_uninitialized": expect_uninitialized,
              "pressure_omitted": omit_pressure, "verified_depth_factors": sum(f["matches_source_bag"] for f in factors),
              "optimized_poses": len(poses),
              "optimized_pose_span_s": (poses[-1][0] - poses[0][0]) / NS if poses else 0,
              "publisher_endpoints": {gid: sorted(names) for gid, names in pubs.items()},
              "input_endpoints": {topic: {gid: sorted(names) for gid, names in endpoints.items()}
                                  for topic, endpoints in input_endpoints.items()},
              "clock_samples": len(ticks),
              "truth_and_control_excluded": clean_graph, "player_exit": playback_rc,
              "estimator_exit_after_cleanup": solver_rc,
              "sonar_omitted": omit_sonar, "optimized_pose_max_gap_s": max(
                  ((b[0]-a[0])/NS for a, b in zip(poses, poses[1:])), default=0.0)}
    if sonar:
        result.update(sonar_beams_in_bag=sonar_audit["source_beams"],
                      sonar_beams_received=sum(sonar_audit["input_status_counts"].values()),
                      sonar_input_candidates=sonar_audit["input_status_counts"].get("accepted_candidate_only", 0),
                      verified_sonar_factors=sum(f["matches_source_and_window"] for f in sonar_audit["factors"]),
                      sonar_empty_state_windows=sum(not w["candidates"] for w in sonar_audit["windows"].values()))
    with (out / "poses.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(("stamp_ns", "frame_id", "child_frame_id", "x", "y", "z", "qx", "qy", "qz", "qw"))
        writer.writerows(poses)
    if dynamic_packet or live:
        with (out / "dynamic-twist.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("stamp_ns", "frame_id", "vx", "vy", "vz"))
            writer.writerows(dynamic_velocities)
    (out / "summary.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result))
    return int(bool(failures))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("config", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--sim-depth-density", type=float)
    parser.add_argument("--sim-depth-gravity", type=float)
    parser.add_argument("--omit-pressure", action="store_true", help="exercise depth-enabled estimator without pressure")
    parser.add_argument("--sim-sonar", action="store_true", help="enable audited experimental MSIS input")
    parser.add_argument("--omit-sonar", action="store_true", help="exercise sonar-enabled estimator without beams")
    parser.add_argument("--expect-uninitialized", action="store_true",
                        help="require an explicit startup refusal and no pose output")
    parser.add_argument("--ping360-calibration", type=Path,
                        help="launch opt-in ROS front end using only config_snapshot/robot.scn in this capture")
    parser.add_argument("--live-seed-boot-ns", type=int, help="arm isolated sensor-only live startup from this source tick")
    parser.add_argument("--estimator-binary", type=Path,help="explicit frozen executable for an isolated paired replay")
    args = parser.parse_args()
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not domain.isdigit() or not 1 <= int(domain) <= 232 or domain == "73":
        parser.error("use a separate localhost-only DDS domain")
    if not (args.bag / "metadata.yaml").is_file() or not args.config.is_file():
        parser.error("expected a finalized rosbag and B0 configuration file")
    if args.estimator_binary and not (args.estimator_binary.is_file() and os.access(args.estimator_binary,os.X_OK)):
        parser.error("explicit estimator executable unavailable")
    depth = args.sim_depth_density, args.sim_depth_gravity
    if any(x is not None for x in depth) and not all(x is not None and math.isfinite(x) and x > 0 for x in depth):
        parser.error("explicit positive pressure density and gravity are both required for simulation depth")
    if args.omit_pressure and args.sim_depth_density is None:
        parser.error("--omit-pressure is only for testing the depth-enabled estimator")
    if args.omit_sonar and not args.sim_sonar:
        parser.error("--omit-sonar requires the sonar-enabled estimator")
    if args.expect_uninitialized and args.sim_sonar:
        parser.error("the startup refusal check uses the VIO/depth path without sonar")
    if args.live_seed_boot_ns is not None:
        conflicts = ("STAGE2_DYNAMIC_REPLAY_SEED", "STAGE2_VIO_STARTUP_MODE", "STAGE2_RELATIVE_XY_MODE",
                     "STAGE2_RELATIVE_XY_MANIFEST", "STAGE2_RELATIVE_XY_STREAM")
        if (args.live_seed_boot_ns <= 0 or os.environ.get("STAGE2_DYNAMIC_LIVE_START") != "1"
                or any(key in os.environ for key in conflicts) or args.sim_sonar or args.omit_pressure
                or args.sim_depth_density is None or bool(args.ping360_calibration) == args.expect_uninitialized):
            parser.error("live startup requires isolated native live mode, sensor-only VIO/depth and "
                         "the acoustic front end only for the positive trial")
    elif "STAGE2_DYNAMIC_LIVE_START" in os.environ:
        parser.error("live startup cannot be enabled outside an explicit live startup test")
    if args.live_seed_boot_ns is None and args.ping360_calibration is not None and (os.environ.get("STAGE2_RELATIVE_XY_STREAM") != "1" or
            os.environ.get("STAGE2_RELATIVE_XY_MODE") not in ("on","off") or
            "STAGE2_RELATIVE_XY_MANIFEST" in os.environ or not args.sim_sonar or args.omit_sonar or
            args.sim_depth_density is None or args.omit_pressure):
        parser.error("streaming requires the opt-in native build, both MSIS and pressure, and no manifest")
    return run(args.bag, args.config, args.out, *depth, omit_pressure=args.omit_pressure,
               sonar=args.sim_sonar, omit_sonar=args.omit_sonar, expect_uninitialized=args.expect_uninitialized,
               ping360_calibration=args.ping360_calibration, live_seed_boot_ns=args.live_seed_boot_ns,
               estimator_binary=args.estimator_binary)


if __name__ == "__main__":
    raise SystemExit(main())
