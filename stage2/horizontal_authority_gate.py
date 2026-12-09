"""Shadow a controller wrench while validating horizontal authority in isolated T2."""

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import time

from acoustic_xy_guard import FRESH_NS, NS, XY_HEALTH

RAW_TOPIC = "/stage2_recovery/wrench_raw"
OUTPUT_TOPIC = "/stage2_recovery/wrench_preview"
ZERO = (0.0,) * 6
STATE_MAX_NS = 400_000_000
COMMAND_MAX_NS = 250_000_000
WALL_MAX_NS = 600_000_000
REORDER_NS = 100_000_000
ARM_NS = 500_000_000
MAX_XY_N = 8.0
XY_SLEW_NPS = 4.0


@dataclass(frozen=True)
class Command:
    source_ns: int
    arrival_ns: int
    axes: tuple
    frame: str


@dataclass(frozen=True)
class Decision:
    state: str
    reason: str
    command: Command | None
    axes: tuple


class HorizontalAuthorityGate:
    def __init__(self, allow_diagnostic=False):
        self.allow_diagnostic = allow_diagnostic
        self.clock = self.clock_wall = 0
        self.clock_regressed = False
        self.command = self.future_command = None
        self.health = self.future_health = None
        self.ready_since = None
        self.last_step_ns = 0
        self.xy = ZERO[:2]

    def on_clock(self, stamp, wall):
        if stamp < self.clock:
            self.clock_regressed = True
        if stamp > self.clock:
            self.clock, self.clock_wall = stamp, wall
        if self.future_command and self.future_command.source_ns <= stamp:
            if self.command is None or self.command.source_ns < self.future_command.source_ns:
                self.command = self.future_command
            self.future_command = None
        if self.future_health and self.future_health[0]["source_ns"] <= stamp:
            if self.health is None or self.health[0]["source_ns"] < self.future_health[0]["source_ns"]:
                self.health = self.future_health
            self.future_health = None

    def on_command(self, stamp, axes, frame, wall):
        if (type(stamp) is not int or stamp <= 0 or len(axes) != 6 or
                not all(math.isfinite(v) for v in axes) or (self.clock and stamp > self.clock + REORDER_NS)):
            self.command = self.future_command = None
            return False
        sample = Command(stamp, wall, tuple(axes), frame)
        slot = "future_command" if stamp > self.clock else "command"
        previous = getattr(self, slot)
        if previous is not None and stamp <= previous.source_ns:
            return False
        setattr(self, slot, sample)
        return slot == "command"

    def on_health(self, sample, wall):
        if not isinstance(sample, dict):
            self.health = self.future_health = None
            return
        stamp = sample.get("source_ns")
        if type(stamp) is not int or stamp <= 0 or (self.clock and stamp > self.clock + REORDER_NS):
            self.health = self.future_health = None
            return
        slot = "future_health" if stamp > self.clock else "health"
        previous = getattr(self, slot)
        if previous is None or stamp > previous[0]["source_ns"]:
            setattr(self, slot, (sample, wall))

    def health_issue(self, wall):
        if self.health is None:
            return "no_health"
        sample, arrival = self.health
        stamp = sample["source_ns"]
        if self.clock - stamp > STATE_MAX_NS or wall - arrival > WALL_MAX_NS:
            return "health_stale"
        if sample.get("status") != "acoustic_recent":
            return "acoustic_degraded"
        control_valid = sample.get("horizontal_control_valid")
        if control_valid is not True and not (self.allow_diagnostic and control_valid is False):
            return "health_not_control_valid"
        anchor = sample.get("last_moving_ns")
        if (type(anchor) is not int or not 0 < anchor <= stamp or
                type(sample.get("acoustic_age_ns")) is not int or sample["acoustic_age_ns"] != stamp - anchor):
            return "invalid_acoustic_stamp"
        if self.clock - anchor > FRESH_NS:
            return "acoustic_stale"
        return None

    def step(self, wall):
        now = self.clock
        dt = (now - self.last_step_ns) / NS
        self.last_step_ns = now
        cmd = self.command
        issue = None
        if self.clock_regressed:
            issue = "clock_regressed"
        elif not now or wall - self.clock_wall > WALL_MAX_NS:
            issue = "clock_stale"
        elif cmd is None:
            issue = "no_command"
        elif now - cmd.source_ns > COMMAND_MAX_NS or wall - cmd.arrival_ns > WALL_MAX_NS:
            issue = "command_stale"
        if issue:
            self.ready_since = None
            self.xy = ZERO[:2]
            return Decision("blocked", issue, cmd, ZERO)

        issue = self.health_issue(wall)
        if issue:
            self.ready_since = None
            self.xy = ZERO[:2]
            return Decision("blocked", issue, cmd, (*self.xy, *cmd.axes[2:]))

        if self.ready_since is None:
            self.ready_since = now
        elapsed = now - self.ready_since
        if elapsed < ARM_NS:
            return Decision("arming", "healthy_dwell", cmd, (*self.xy, *cmd.axes[2:]))

        first_active = self.ready_since + ARM_NS
        # Slope limit itself ramps from zero. Do not borrow time from the
        # blocked/dwell portion of this sample, or step a queued old command.
        step_seconds = min(dt, (now - first_active) / NS)
        magnitude = math.hypot(*cmd.axes[:2])
        ratio = min(1.0, MAX_XY_N / magnitude) if magnitude else 1.0
        delta = tuple(v * ratio - old for v, old in zip(cmd.axes[:2], self.xy))
        size = math.hypot(*delta)
        scale = min(1.0, XY_SLEW_NPS * step_seconds / size) if size else 1.0
        self.xy = tuple(old + v * scale for old, v in zip(self.xy, delta))
        state = "ramping" if elapsed < ARM_NS + MAX_XY_N / XY_SLEW_NPS * NS else "enabled"
        return Decision(state, "acoustic_recent", cmd, (*self.xy, *cmd.axes[2:]))


def main():
    from geometry_msgs.msg import WrenchStamped
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--raw-topic", default=RAW_TOPIC)
    parser.add_argument("--output-topic", default=OUTPUT_TOPIC)
    parser.add_argument("--allow-diagnostic-health", action="store_true")
    args = parser.parse_args()
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if (os.environ.get("STAGE2_ACOUSTIC_NATIVE") != "1" or
            os.environ.get("ROS_LOCALHOST_ONLY") != "1" or not domain.isdigit() or
            not 1 <= int(domain) <= 232 or int(domain) == 73):
        parser.error("use only an isolated local Stonefish experiment")
    if args.raw_topic == args.output_topic or not all(t.startswith("/") for t in (args.raw_topic, args.output_topic)):
        parser.error("choose distinct absolute input/output names")

    def ns(stamp):
        return stamp.sec * NS + stamp.nanosec

    class GateNode(Node):
        def __init__(self, trace):
            super().__init__("stage2_horizontal_authority_gate")
            self.log = trace
            self.core = HorizontalAuthorityGate(args.allow_diagnostic_health)
            self.pub = self.create_publisher(WrenchStamped, args.output_topic, 10)
            qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock, "/clock", self.on_clock, qos)
            self.create_subscription(String, XY_HEALTH, self.on_health, 10)
            self.create_subscription(WrenchStamped, args.raw_topic, self.on_wrench, 10)
            self.create_timer(0.02, self.check)
            self.last_state = None
            self.sent = False
            self.report("configured", raw_topic=args.raw_topic, output_topic=args.output_topic,
                        health_topic=XY_HEALTH, allow_diagnostic=args.allow_diagnostic_health,
                        state_max_ns=STATE_MAX_NS, command_max_ns=COMMAND_MAX_NS, wall_max_ns=WALL_MAX_NS,
                        acoustic_fresh_ns=FRESH_NS, arm_ns=ARM_NS, max_xy_n=MAX_XY_N, xy_slew_nps=XY_SLEW_NPS)

        def report(self, event, **data):
            self.log.write(json.dumps(dict(event=event, **data), allow_nan=False) + "\n")

        def on_clock(self, clock):
            earlier = self.core.command
            self.core.on_clock(ns(clock.clock), time.monotonic_ns())
            self.check(self.core.command is not earlier)

        def on_health(self, msg):
            try:
                sample = json.loads(msg.data, parse_constant=lambda _: None)
            except ValueError:
                sample = None
            self.core.on_health(sample, time.monotonic_ns())
            self.check()

        def on_wrench(self, msg):
            f, t = msg.wrench.force, msg.wrench.torque
            accepted = self.core.on_command(ns(msg.header.stamp), (f.x, f.y, f.z, t.x, t.y, t.z),
                                            msg.header.frame_id, time.monotonic_ns())
            self.check(accepted)

        def check(self, raw_arrived=False):
            wall = time.monotonic_ns()
            result = self.core.step(wall)
            stage = (result.state, result.reason)
            changed = self.last_state != stage
            current_health = self.core.health[0] if self.core.health else None
            if changed:
                self.report("transition", previous_state=self.last_state[0] if self.last_state else None,
                            state=result.state, reason=result.reason, source_ns=self.core.clock,
                            wall_ns=wall, health=current_health)
                self.last_state = stage
            # Publish on each fresh raw command, or once on a watchdog/degrade
            # transition. Never keep an old command alive at the allocator.
            if not (raw_arrived or (changed and self.sent and result.state == "blocked")):
                return
            self.sent = True
            out = WrenchStamped()
            sec, nsec = divmod(self.core.clock, NS)
            out.header.stamp.sec, out.header.stamp.nanosec = sec, nsec
            if result.command is not None:
                out.header.frame_id = result.command.frame
            f, t = out.wrench.force, out.wrench.torque
            f.x, f.y, f.z, t.x, t.y, t.z = result.axes
            self.pub.publish(out)
            self.report("command", state=result.state, reason=result.reason, source_ns=self.core.clock, wall_ns=wall,
                        command_ns=result.command.source_ns if result.command else None,
                        raw=result.command.axes if result.command else None, output=result.axes, health=current_health)

    done = False

    def halt(*_):
        nonlocal done
        done = True

    rclpy.init(args=[])
    signal.signal(signal.SIGINT, halt)
    signal.signal(signal.SIGTERM, halt)
    with args.trace.open("x", buffering=1) as trace:
        node = GateNode(trace)
        try:
            while not done and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.04)
        finally:
            node.report("shutdown", source_ns=node.core.clock)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
