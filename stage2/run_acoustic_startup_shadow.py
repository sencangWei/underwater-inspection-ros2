#!/usr/bin/env python3
"""Replay only raw acoustic startup sensors and independently audit ROS delivery."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import yaml

from run_b0_vio_smoke import stamp_ns, stop


FRONT_NAME = "stage2_acoustic_startup_shadow"
UNKNOWN_NODE = "_NODE_NAME_UNKNOWN_"
FRONTEND = Path(__file__).with_name("acoustic_startup_shadow.py")
DDS_CONFIG = Path(__file__).resolve().parents[1] / "stage1/config/fastdds.xml"
OUT = "/stage2_diagnostic/acoustic_startup_seed"
TOPICS = ("/clock", "/bluerov2/imu", "/bluerov2/pressure", "/bluerov2/msis/last_beam")
READ_SPLIT = "/events/read_split"
READ_SPLIT_TYPE = "rosbag2_interfaces/msg/ReadSplitEvent"
PLAYER_NAME = "rosbag2_player"
ALLOWED = {*TOPICS, OUT, READ_SPLIT, "/rosout", "/parameter_events"}
NS = 1_000_000_000
MAX_CLOCK_LEAD_NS = 200_000_000
MAX_SEED_AGE_NS = NS


def check_packet(packet, receipt_ns, boot_ns, until_ns):
    anchor, reference, available, publish = (
        packet[k] for k in ("acoustic_anchor_ns", "seed_reference_ns", "evidence_available_ns", "publish_ns")
    )
    if not all(type(t) is int for t in (anchor, reference, available, publish)):
        raise ValueError("seed source stamps must be integer nanoseconds")
    if not 0 < boot_ns <= anchor <= reference <= available <= publish <= until_ns:
        raise ValueError("seed references noncausal timestamps or is outside the replay evidence window")
    if (not receipt_ns or receipt_ns + MAX_CLOCK_LEAD_NS < publish or
            max(receipt_ns, publish) - reference > MAX_SEED_AGE_NS):
        raise ValueError("seed was observed before its source clock or expired at receipt")
    for name in ("velocity_body_mps", "gravity_body_mps2"):
        vec = packet[name]
        if (not isinstance(vec, list) or len(vec) != 3 or
                not all(type(x) in (float, int) and math.isfinite(x) for x in vec)):
            raise ValueError(f"invalid seed vector {name}")
    return dict(receipt_ns=receipt_ns, publish_to_receipt_ns=receipt_ns-publish,
                reference_age_at_receipt_ns=max(receipt_ns, publish)-reference,
                original_anchor_age_at_receipt_ns=max(receipt_ns, publish)-anchor)


def write_json(path, data):
    with path.open("x") as dest:
        json.dump(data, dest, indent=2, allow_nan=False)
        dest.write("\n")


def run(capture, out, boot_ns, until_ns, domain, extra_delay_ms):
    env = dict(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
               FASTRTPS_DEFAULT_PROFILES_FILE=str(DDS_CONFIG),
               OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1")
    os.environ.update(env)
    bag = capture/"raw"
    metadata = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    expected = {row["topic_metadata"]["name"]: row["message_count"]
                for row in metadata["topics_with_message_count"] if row["topic_metadata"]["name"] in TOPICS}
    if set(expected) != set(TOPICS) or min(expected.values()) <= 0:
        raise ValueError("source recording does not contain the four required streams")
    if not (capture/"config_snapshot/robot.scn").is_file():
        raise ValueError("source calibration snapshot lacks robot.scn")

    out.mkdir(parents=True, exist_ok=False)
    snapshot = out/"config_snapshot"
    snapshot.mkdir()
    for name in ("robot.scn", "world.scn", "world-parent-T2.scn", "condition.yaml", "survey_reference.py"):
        src = capture/"config_snapshot"/name
        if src.is_file():
            shutil.copy2(src, snapshot/src.name)
    for src in (bag/"metadata.yaml", DDS_CONFIG, capture/"coverage_capture.json"):
        if src.is_file():
            shutil.copy2(src, snapshot/src.name)
    player_argv = ["ros2", "bag", "play", str(bag), "--disable-keyboard-controls", "--topics", *TOPICS]
    frontend_argv = [sys.executable, str(FRONTEND), str(capture), str(out/"frontend.jsonl"),
                     "--boot-ns", str(boot_ns), "--until-ns", str(until_ns),
                     "--extra-delay-ms", str(extra_delay_ms)]
    write_json(out/"command.json", dict(player=player_argv, frontend=frontend_argv, environment=env,
                                       scope="diagnostic ROS replay, no estimator or control"))

    observed = []
    clock = clock_first = clock_count = 0
    unique_topics = set()
    output_endpoints = {}
    split_endpoints = {}
    child = player = None
    frontend_rc = player_rc = None
    summary = dict(passed=False, domain=domain, boot_ns=boot_ns, until_ns=until_ns, extra_delay_ms=extra_delay_ms,
                   source_bag_counts=expected)
    rclpy.init(args=[])
    node = rclpy.create_node("stage2_acoustic_startup_shadow_audit")
    with (
        (out/"observed.jsonl").open("x", buffering=1) as observation_log,
        (out/"frontend.log").open("x") as child_log,
        (out/"player.log").open("x") as player_log,
    ):
        def clock_update(msg):
            nonlocal clock, clock_first, clock_count
            tick = stamp_ns(msg.clock)
            if tick < clock:
                raise RuntimeError("replayed source clock regressed")
            if not clock_count:
                clock_first = tick
            clock = tick
            clock_count += 1

        def receive(msg):
            record = dict(receipt_ns=clock, receipt_monotonic_ns=time.monotonic_ns(), wire=msg.data)
            observed.append(record)
            observation_log.write(json.dumps(record, allow_nan=False)+"\n")
            if len(observed) > 1:
                raise RuntimeError("expected at most one acoustic seed from this cold start")

        node.create_subscription(Clock, "/clock", clock_update,
                                 QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(String, OUT, receive, 8)

        def spin():
            rclpy.spin_once(node, timeout_sec=.05)
            for topic, types in node.get_topic_names_and_types():
                if node.count_publishers(topic):
                    unique_topics.add(topic)
                    if topic not in ALLOWED:
                        raise RuntimeError(f"non-whitelist publisher in diagnostic domain: {topic}")
                    if topic == READ_SPLIT and set(types) != {READ_SPLIT_TYPE}:
                        raise RuntimeError("unexpected message type on rosbag2 transport event")
            if any(node.count_publishers(topic) > 1 for topic in (*TOPICS, OUT)):
                raise RuntimeError("more than one publisher for diagnostic input or output")
            for endpoint in node.get_publishers_info_by_topic(OUT):
                # Discovery can expose a DDS endpoint before its node name.
                gid = bytes(endpoint.endpoint_gid).hex()
                output_endpoints.setdefault(gid, set()).add(endpoint.node_name)
                if endpoint.node_name not in (UNKNOWN_NODE, FRONT_NAME):
                    raise RuntimeError("diagnostic output publisher is not the expected front end")
            for endpoint in node.get_publishers_info_by_topic(READ_SPLIT):
                gid = bytes(endpoint.endpoint_gid).hex()
                split_endpoints.setdefault(gid, set()).add(endpoint.node_name)
                if endpoint.topic_type != READ_SPLIT_TYPE or endpoint.node_name not in (UNKNOWN_NODE, PLAYER_NAME):
                    raise RuntimeError("rosbag2 transport event publisher is not the expected player and type")

        try:
            spin()
            if any(node.count_publishers(topic) for topic in (*TOPICS, OUT)):
                raise RuntimeError("selected DDS domain already has project publishers")
            child = subprocess.Popen(frontend_argv, stdout=child_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+15
            while True:
                spin()
                if child.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("acoustic startup front end did not register sensor endpoints")
                if (all(any(p.node_name == FRONT_NAME for p in node.get_subscriptions_info_by_topic(topic))
                        for topic in TOPICS)
                        and any(FRONT_NAME in names for names in output_endpoints.values())):
                    break
            player = subprocess.Popen(player_argv, stdout=player_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + metadata["duration"]["nanoseconds"]/NS + 25
            while player.poll() is None:
                spin()
                if child.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("acoustic startup front end died or replay exceeded its duration limit")
            if player.returncode != 0:
                raise RuntimeError(f"rosbag playback exited {player.returncode}")
            end = time.monotonic()+2
            while time.monotonic() < end:
                spin()
                if child.poll() is not None:
                    raise RuntimeError("acoustic startup front end exited before replay drain")
        finally:
            if player is not None:
                player_rc = stop(player)
            if child is not None:
                frontend_rc = stop(child)
            node.destroy_node()
            rclpy.try_shutdown()
            # Save the received frames even if DDS or the frontend failed.
            summary.update(observer_clock_first_ns=clock_first, observer_clock_last_ns=clock,
                           observer_clock_samples=clock_count, observed_publishers=sorted(unique_topics),
                           output_endpoints={k: sorted(v) for k, v in output_endpoints.items()},
                           read_split_endpoints={k: sorted(v) for k, v in split_endpoints.items()},
                           emitted=len(observed), player_exit=player_rc, frontend_exit=frontend_rc)
            if sys.exc_info()[0] is not None:
                summary["issues"] = [str(sys.exc_info()[1])]
                write_json(out/"summary.json", summary)

    try:
        if frontend_rc != 0:
            raise RuntimeError(f"acoustic startup front end exited {frontend_rc}")
        if not 0 < clock_first <= boot_ns < until_ns <= clock or clock_count < 2:
            raise RuntimeError("observer did not receive source clock across the requested evaluation interval")
        if len(output_endpoints) != 1 or next(iter(output_endpoints.values()))-{UNKNOWN_NODE} != {FRONT_NAME}:
            raise RuntimeError("unexpected output endpoint identity or duplicate publishers during replay")
        if READ_SPLIT in unique_topics and (len(split_endpoints) != 1
                or next(iter(split_endpoints.values()))-{UNKNOWN_NODE} != {PLAYER_NAME}):
            raise RuntimeError("rosbag2 transport event publisher did not resolve to the single expected player")
        trace = [json.loads(row) for row in (out/"frontend.jsonl").read_text().splitlines()]
        if not trace or trace[-1]["event"] != "shutdown":
            raise RuntimeError("diagnostic trace did not record normal shutdown")
        packets = [entry["wire"] for entry in trace if entry["event"] == "seed_published"]
        if [entry["wire"] for entry in observed] != packets:
            raise RuntimeError("observed ROS seed messages differ from front-end publication trace")
        summary.update(counts=trace[-1].get("counts", {}),
                       rejected_events=sum("reject" in entry["event"] for entry in trace))
        if observed:
            data = json.loads(observed[0]["wire"])
            summary["seed_timing"] = check_packet(data, observed[0]["receipt_ns"], boot_ns, until_ns)
        summary["passed"] = True
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, IndexError) as exc:
        summary["issues"] = [str(exc)]
        raise
    finally:
        write_json(out/"summary.json", summary)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--boot-ns", required=True, type=int)
    p.add_argument("--until-ns", required=True, type=int)
    p.add_argument("--domain", required=True, type=int)
    p.add_argument("--extra-delay-ms", default=0, type=int)
    a = p.parse_args()
    if not (0 < a.boot_ns < a.until_ns < 1 << 62 and 1 <= a.domain <= 232 and a.domain != 73
            and 0 <= a.extra_delay_ms <= 5000):
        p.error("expected a positive source-clock window, separate localhost DDS domain and delay of 0–5000 ms")
    run(a.capture.resolve(), a.out.resolve(), a.boot_ns, a.until_ns, a.domain, a.extra_delay_ms)


if __name__ == "__main__":
    main()
