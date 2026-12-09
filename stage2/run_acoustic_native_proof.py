"""Sensor-only native SVIn2 replay, with a camera-free estimator and isolated DDS audit."""
import argparse
from contextlib import ExitStack
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import yaml

from acoustic_startup_shadow import NATIVE_RELATIVE, NATIVE_SEED
from acoustic_xy_guard import NODE as GUARD_NAME, XY_HEALTH, XY_ODOM
from run_acoustic_startup_shadow import ALLOWED, DDS_CONFIG, FRONTEND, FRONT_NAME, OUT, READ_SPLIT, READ_SPLIT_TYPE
from run_b0_vio_smoke import IMU, ODOM, PRESSURE, stamp_ns, stop

ROOT = Path(__file__).resolve().parents[1]
SENSOR_TOPICS = ("/clock", IMU, PRESSURE, "/bluerov2/msis/last_beam")
NAMESPACE = "/stage2_vio"
NATIVE_NAME = "okvis_node"
NATIVE_AUX = ("/tf", "/tf_static", *(f"{NAMESPACE}/{name}" for name in (
    "keyframe_imageL", "keyframe_pose", "keyframe_points", "svin_health", "okvis_points_matched",
    "okvis_points_unmatched", "okvis_points_transferred", "okvis_path", "okvis_transform", "okvis_mesh",
)))
IMPORTED_PREFIX = ROOT/".local/stage2-svin2-acoustic-native/install"
TILT_PREFIX = ROOT/".local/stage2-svin2-acoustic-tilt-retention/install"
FROZEN_TOOL = ROOT/"evidence/phase2/svin2-acoustic-tilt-retention-20261208/replay_frozen_packets.py"


def write_json(path, data):
    with path.open("x") as file:
        file.write(json.dumps(data, indent=2, allow_nan=False)+"\n")


def run(capture, config, out, boot, until, mode, domain, tilt_prior=None, frozen=None, guarded_xy=False):
    native_env = dict(STAGE2_ACOUSTIC_NATIVE="1", STAGE2_DYNAMIC_LIVE_START="1", STAGE2_RELATIVE_XY_STREAM="1",
                      STAGE2_RELATIVE_XY_MODE="on" if mode == "on" else "off", STAGE2_VIO_STATE_TRACE="1",
                      STAGE2_DEPTH_FACTOR_TRACE="1", ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1",
                      RMW_IMPLEMENTATION="rmw_fastrtps_cpp", FASTRTPS_DEFAULT_PROFILES_FILE=str(DDS_CONFIG),
                      OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    for k in ("STAGE2_VIO_STARTUP_MODE", "STAGE2_DYNAMIC_REPLAY_SEED", "STAGE2_RELATIVE_XY_MANIFEST",
              "STAGE2_KEEP_ACOUSTIC_TILT_PRIOR"):
        os.environ.pop(k, None)
    if tilt_prior:
        native_env["STAGE2_KEEP_ACOUSTIC_TILT_PRIOR"] = "1" if tilt_prior == "keep" else "0"
    os.environ.update(native_env)
    prefix = Path(subprocess.check_output(["ros2","pkg","prefix","okvis_ros"], text=True).strip()).resolve()
    binary = prefix/"lib/okvis_ros/okvis_node"
    if prefix != (TILT_PREFIX if tilt_prior else IMPORTED_PREFIX).resolve() or not binary.is_file():
        raise ValueError("expected the dedicated native acoustic SVIn2 build")
    bag = capture/"raw"
    meta = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    expected = {row["topic_metadata"]["name"]: row["message_count"]
                for row in meta["topics_with_message_count"] if row["topic_metadata"]["name"] in SENSOR_TOPICS}
    if set(expected) != set(SENSOR_TOPICS) or not all(expected.values()):
        raise ValueError("recording lacks the four original topics")
    out.mkdir(parents=True, exist_ok=False)
    snapshot = out/"config_snapshot"
    snapshot.mkdir()
    for file in (config, capture/"config_snapshot/robot.scn", capture/"config_snapshot/world.scn",
                 capture/"config_snapshot/condition.yaml", prefix.parent/"source-provenance.json", bag/"metadata.yaml"):
        if file.is_file():
            shutil.copy2(file, snapshot/file.name)

    estimator = [str(binary), "--ros-args", "-r", f"__ns:={NAMESPACE}", "-r", f"imu:={IMU}",
                 "-p", "use_sim_time:=true", "-p", f"config_filename:={config}",
                 "-p", "synchronized_compressed_images:=false",
                 "-p", "depth_pressure_model:=stonefish_gauge", "-p", "depth_pressure_frame:=bluerov2/pressure",
                 "-p", "depth_water_density_kg_m3:=1031.0", "-p", "depth_gravity_m_s2:=9.81", "-p", "depth_pressure_trace:=true"]
    front = [sys.executable,str(FRONTEND),str(capture),str(out/"frontend.jsonl"),"--boot-ns",str(boot),"--until-ns",str(until)]
    if frozen:
        front[1] = str(FROZEN_TOOL)
        front.insert(4,str(frozen))
        shutil.copy2(frozen,snapshot/"frozen_acoustic_measurements.json")
    elif mode != "withhold":
        front.append("--native-proof")
    player = ["ros2","bag","play",str(bag),"--disable-keyboard-controls","--topics",*SENSOR_TOPICS]
    guard = [sys.executable,str(Path(__file__).with_name("acoustic_xy_guard.py")),str(out/"xy_guard.jsonl")] if guarded_xy else None
    write_json(out/"command.json",dict(estimator=estimator,frontend=front,player=player,guard=guard, mode=mode,boot_ns=boot,
                                     until_ns=until, env=native_env, binary_sha256=sha256(binary.read_bytes()).hexdigest(),
                                     config_sha256=sha256(config.read_bytes()).hexdigest(),tilt_prior=tilt_prior,
                                     frozen_measurements_sha256=sha256(frozen.read_bytes()).hexdigest() if frozen else None))

    rclpy.init(args=[])
    audit = rclpy.create_node("stage2_acoustic_native_audit")
    clock, clock_count, poses = 0, 0, 0
    corrected_count = health_count = 0
    packets = {name: [] for name in (OUT,NATIVE_SEED,NATIVE_RELATIVE)}
    seen = {}
    jobs = {}
    summary = dict(passed=False, mode=mode, expected=expected)

    with ExitStack() as stack:
        def pose_csv(name):
            writer=csv.writer(stack.enter_context((out/name).open("x",newline="",buffering=1)))
            writer.writerow(("stamp_ns","frame_id","child_frame_id","x","y","z","qx","qy","qz","qw","vx","vy","vz"))
            return writer

        pose_writer=pose_csv("poses.csv")
        xy_writer=pose_csv("xy_poses.csv") if guard else None
        health_log=stack.enter_context((out/"xy_health.jsonl").open("x",buffering=1)) if guard else None
        obs_file = stack.enter_context((out/"observed.jsonl").open("x", buffering=1))

        def observe_clock(msg):
            nonlocal clock, clock_count
            new = stamp_ns(msg.clock)
            if new < clock:
                raise RuntimeError("regressed /clock")
            clock = new
            clock_count += 1

        def observe_odom(msg,corrected=False):
            nonlocal poses,corrected_count
            if mode == "withhold":
                raise RuntimeError("native estimate published with seed withheld")
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
            writer=xy_writer if corrected else pose_writer
            writer.writerow((stamp_ns(msg.header.stamp),msg.header.frame_id,msg.child_frame_id,
                             p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,v.z))
            if corrected:
                corrected_count+=1
            else:
                poses+=1

        def observe_health(msg):
            nonlocal health_count
            report=json.loads(msg.data)
            if report.get("horizontal_control_valid") is not False or report.get("uncertainty_calibrated") is not False:
                raise RuntimeError("diagnostic guard output presented itself as trusted control feedback")
            health_log.write(msg.data+"\n")
            health_count+=1

        def observe_packet(topic, msg):
            packets[topic].append(msg.data)
            obs_file.write(json.dumps(dict(topic=topic, clock_ns=clock, wire=msg.data))+"\n")

        best_effort = QoSProfile(depth=1024,reliability=ReliabilityPolicy.BEST_EFFORT)
        audit.create_subscription(Clock,"/clock",observe_clock,best_effort)
        audit.create_subscription(Odometry,ODOM,observe_odom,best_effort)
        extra_allowed={XY_ODOM,XY_HEALTH} if guard else set()
        if guard:
            audit.create_subscription(Odometry,XY_ODOM,lambda msg:observe_odom(msg,True),best_effort)
            audit.create_subscription(String,XY_HEALTH,observe_health,10)
        for name in packets:
            audit.create_subscription(String,name,lambda msg, topic=name: observe_packet(topic,msg),32)

        def spin():
            rclpy.spin_once(audit, timeout_sec=.02)
            for topic, _ in audit.get_topic_names_and_types():
                pubs = audit.get_publishers_info_by_topic(topic)
                if not pubs:
                    continue
                if topic not in (ALLOWED | set(NATIVE_AUX) | {ODOM,NATIVE_SEED,NATIVE_RELATIVE} | extra_allowed):
                    raise RuntimeError(f"unexpected sensor/control/truth publisher: {topic}")
                for ep in pubs:
                    gid = bytes(ep.endpoint_gid).hex()
                    seen.setdefault(topic,{}).setdefault(gid,set()).add(ep.node_name)
                    expected_publisher = (NATIVE_NAME if topic in (*NATIVE_AUX,ODOM) else FRONT_NAME
                                          if topic in packets else "rosbag2_player"
                                          if topic in (*SENSOR_TOPICS,READ_SPLIT) else GUARD_NAME
                                          if topic in extra_allowed else None)
                    if expected_publisher and ep.node_name not in (expected_publisher,"_NODE_NAME_UNKNOWN_"):
                        raise RuntimeError(f"unexpected publisher on {topic}: {ep.node_name}")
                    if topic == READ_SPLIT and ep.topic_type != READ_SPLIT_TYPE:
                        raise RuntimeError("unexpected rosbag2 read event type")
            if any(len(seen.get(t,{})) > 1 for t in (*SENSOR_TOPICS,*packets,ODOM,*extra_allowed)):
                raise RuntimeError("duplicated source/publisher in isolated DDS domain")
            if guard and any(ep.node_name not in ("stage2_acoustic_native_audit","_NODE_NAME_UNKNOWN_")
                             for topic in extra_allowed for ep in audit.get_subscriptions_info_by_topic(topic)):
                raise RuntimeError("unexpected consumer of guarded diagnostic state")

        def start(key, argv):
            log = stack.enter_context((out/f"{key}.log").open("x"))
            jobs[key] = subprocess.Popen(argv,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)

        def has_endpoint(topic, node_name, publishers=False):
            info = audit.get_publishers_info_by_topic(topic) if publishers else audit.get_subscriptions_info_by_topic(topic)
            return any(ep.node_name == node_name for ep in info)

        try:
            start("native",estimator)
            start("frontend",front)
            if guard:
                start("guard",guard)
            deadline = time.monotonic()+20
            while True:
                spin()
                if any(proc.poll() is not None for proc in jobs.values()) or time.monotonic()>deadline:
                    raise RuntimeError("native+frontend graph was not ready")
                if (all(has_endpoint(t,FRONT_NAME) for t in SENSOR_TOPICS) and
                    all(has_endpoint(t,NATIVE_NAME) for t in (IMU,PRESSURE,NATIVE_SEED,NATIVE_RELATIVE)) and
                    has_endpoint(ODOM,NATIVE_NAME,True) and
                    (mode == "withhold" or has_endpoint(NATIVE_SEED,FRONT_NAME,True)) and
                    (not guard or (has_endpoint(XY_ODOM,GUARD_NAME,True) and
                                   all(has_endpoint(t,GUARD_NAME) for t in (ODOM,NATIVE_RELATIVE,"/clock"))))):
                    break
            start("player",player)
            end = time.monotonic()+meta["duration"]["nanoseconds"]*1e-9+30
            while jobs["player"].poll() is None:
                spin()
                if any(proc.poll() is not None for key,proc in jobs.items() if key!="player") or time.monotonic()>end:
                    raise RuntimeError("native/frontend exited or replay exceeded deadline")
            if jobs["player"].returncode != 0:
                raise RuntimeError(f"rosbag2 player exited {jobs['player'].returncode}")
            end = time.monotonic()+2
            while time.monotonic() < end:
                spin()
                if any(proc.poll() is not None for key,proc in jobs.items() if key!="player"):
                    raise RuntimeError("native/frontend exited during drain")
            summary["passed"] = True
        except Exception as e:
            summary["issues"] = [str(e)]
            raise
        finally:
            codes = {k: stop(jobs[k]) for k in ("player","native","frontend","guard") if k in jobs}
            summary.update(exit_codes=codes, latest_clock_ns=clock, observer_clock_count=clock_count, poses=poses,
                           guarded_poses=corrected_count,guard_health_messages=health_count,
                           received={k:len(v) for k,v in packets.items()},
                           publisher_identities={k:{gid:sorted(names) for gid,names in p.items()} for k,p in seen.items()})
            if summary["passed"] and any(v != 0 for v in codes.values()):
                summary.update(passed=False,issues=["nonzero subprocess exit after cleanup"])
            write_json(out/"summary.json",summary)
            audit.destroy_node()
            rclpy.try_shutdown()
    return int(not summary["passed"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("capture","config","out"):
        p.add_argument(name,type=Path)
    p.add_argument("--boot-ns",type=int,required=True)
    p.add_argument("--until-ns",type=int,required=True)
    p.add_argument("--domain",type=int,required=True)
    p.add_argument("--mode",choices=("on","off","withhold"),required=True)
    p.add_argument("--tilt-prior",choices=("drop","keep"))
    p.add_argument("--frozen-frontend",type=Path)
    p.add_argument("--guarded-xy",action="store_true",help="parallel diagnostic-only XY correction; native factors must be off")
    a=p.parse_args()
    if bool(a.tilt_prior) != bool(a.frozen_frontend) or (a.tilt_prior and a.mode != "on"):
        p.error("the tilt A/B requires ON mode and the exact same frozen causal front-end packets")
    if a.guarded_xy and a.mode!="off":
        p.error("guarded XY requires the native sonar factor to stay out of the inertial graph")
    if not 0<a.boot_ns<a.until_ns or not 1<=a.domain<=232 or a.domain==73:
        p.error("need a bounded source-clock interval and an isolated ROS domain")
    return run(a.capture.resolve(),a.config.resolve(),a.out.resolve(),a.boot_ns,a.until_ns,a.mode,a.domain,
               a.tilt_prior,a.frozen_frontend.resolve() if a.frozen_frontend else None,a.guarded_xy)


if __name__ == "__main__":
    raise SystemExit(main())
