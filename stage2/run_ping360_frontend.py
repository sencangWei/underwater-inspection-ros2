"""Run the Ping360 ROS front end without a camera, estimator, or control."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String
import yaml

from ping360_stream import OUT, old
from run_b0_vio_smoke import FORBIDDEN, stop


TOPICS = (old.SONAR, old.IMU, old.PRESSURE, "/clock")
FRONTEND = Path(__file__).with_name("ping360_stream.py")


def replay_wall_limit(bag):
    metadata = yaml.safe_load((bag/"metadata.yaml").read_text())["rosbag2_bagfile_information"]
    duration = metadata["duration"]["nanoseconds"]
    if type(duration) is not int or not 0 < duration <= 180_000_000_000:
        raise ValueError("Ping360 audit expects a sealed recording up to 180 wall seconds")
    return max(60., duration/1e9+15.)


def run(capture, out, *, sector=(old.LO, old.HI), condition_on_sim_rotation=False):
    bag = capture / "raw"
    limit = replay_wall_limit(bag)
    out.mkdir(parents=True, exist_ok=False)
    player = ["ros2", "bag", "play", str(bag), "--disable-keyboard-controls", "--topics", *TOPICS]
    frontend = [sys.executable, str(FRONTEND), str(capture), str(out/"frontend.jsonl"),
                "--sector", *(str(bound) for bound in sector)]
    if condition_on_sim_rotation:
        frontend.append("--condition-on-sim-rotation")
    (out/"command.json").write_text(json.dumps(dict(player=player, frontend=frontend,
                                                     playback_wall_limit_s=limit), indent=2)+"\n")
    rclpy.init()
    observer = rclpy.create_node("stage2_ping360_frontend_audit")
    output = []
    observer.create_subscription(String, OUT, lambda msg: output.append(msg.data), 32)

    def spin():
        rclpy.spin_once(observer, timeout_sec=.05)
        if any(observer.count_publishers(k) for k in FORBIDDEN) or observer.count_publishers("/clock") > 1:
            raise RuntimeError("unexpected truth/control publisher or second clock")
        if observer.count_publishers(OUT) > 1:
            raise RuntimeError("unexpected acoustic output publisher")

    source = replay = None
    with (out/"frontend.log").open("x") as log, (out/"player.log").open("x") as playlog:
        try:
            source = subprocess.Popen(frontend, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+15
            while not (all(any(p.node_name == "stage2_ping360_stream"
                               for p in observer.get_subscriptions_info_by_topic(topic)) for topic in TOPICS)
                       and observer.count_publishers(OUT) == 1):
                spin()
                if source.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("front end failed to register sensor endpoints")
            replay = subprocess.Popen(player, stdout=playlog, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+limit
            while replay.poll() is None:
                spin()
                if source.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("front end died or bag exceeded replay limit")
            if replay.returncode != 0:
                raise RuntimeError(f"nonzero player exit {replay.returncode}")
            end = time.monotonic()+2
            while time.monotonic() < end and source.poll() is None:
                spin()
        finally:
            if replay is not None:
                stop(replay)
            rc = stop(source) if source is not None else None
            observer.destroy_node()
            rclpy.try_shutdown()
    if rc != 0:
        raise RuntimeError(f"nonzero front end exit {rc}")
    (out/"observed-packets.txt").write_text("".join(packet+"\n" for packet in output))
    trace = [json.loads(line) for line in (out/"frontend.jsonl").read_text().splitlines()]
    if output != [entry["wire"] for entry in trace if entry["event"] == "published"]:
        raise RuntimeError("incomplete ROS subscriber delivery or mismatched front-end trace")
    (out/"summary.json").write_text(json.dumps(dict(passed=True, emitted=len(output),
        rejected=sum(e["event"] == "rejected" for e in trace), counts=trace[-1]["counts"]),
        indent=2)+"\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--sector", nargs=2, type=int, default=(old.LO, old.HI))
    p.add_argument("--condition-on-sim-rotation", action="store_true")
    a = p.parse_args()
    run(a.capture.resolve(), a.out.resolve(), sector=tuple(a.sector),
        condition_on_sim_rotation=a.condition_on_sim_rotation)


if __name__ == "__main__":
    main()
