#!/usr/bin/env python3
"""Shadow-only moving seed from ROS Ping360, IMU and pressure; no estimator subscribes."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import os
from pathlib import Path
import signal
import sys
from time import monotonic_ns

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure, Imu, LaserScan
from std_msgs.msg import String

import acoustic_surfels
from ping360_stream import Inputs, MAX_JOB_AGE_NS, OUT as NATIVE_RELATIVE, evaluate, fit, old, wire

SOLVER = Path(__file__).resolve().parents[1] / "evidence/phase2/svin2-dynamic-start-20261208"
sys.path.insert(0, str(SOLVER))
from start_probe import BIAS_PATH, G, MIN_ACOUSTIC_PAIRS, NS, metric, propagate_seed, solve_acoustic


OUT = "/stage2_diagnostic/acoustic_startup_seed"
NATIVE_SEED = "/stage2_startup/dynamic_seed"
TOPICS = (old.SONAR, old.IMU, old.PRESSURE, "/clock")
MAX_WARP_S = 5.5          # Same-direction comparison; three observed legs ~= 5.25 s.
HISTORY_NS = 32 * NS      # Four non-overlapping pairs plus a delayed result.
MAX_ANCHOR_AGE_NS = 1_600_000_000  # Diagnostic budget: half sweep + fit/fresh-bracket margin.
MAX_IMU_HEAD_NS = 60_000_000       # Existing startup integration interpolation bound.


def make_payload(solved, imu, bias, now):
    """Return a propagated diagnostic seed or a reason, without disguising anchor age."""
    if solved["status"] != "accepted":
        return None, solved["reason"]
    anchor = solved["seed"]["stamp_ns"]
    if not 0 < anchor <= solved["available_ns"]:
        return None, "noncausal_seed_support"
    if now < solved["available_ns"]:
        return None, "waiting_for_causal_evidence"
    if now - anchor > MAX_ANCHOR_AGE_NS:
        return None, "acoustic_anchor_stale"
    stamps = imu[0]
    if not len(stamps) or not 0 <= now-int(stamps[-1]) <= MAX_IMU_HEAD_NS or int(stamps[-1]) < anchor:
        return None, "waiting_for_fresh_imu"
    target = int(stamps[-1])
    try:
        carried = propagate_seed(imu, solved["seed"], target, bias)
    except ValueError as exc:
        return None, str(exc)
    v = carried["velocity_body_mps"]
    g = carried["gravity_body_mps2"]
    if not np.isfinite([v, g]).all() or np.linalg.norm(v) > 1 or abs(np.linalg.norm(g)-G) > .05 or abs(g[0])/G >= .95:
        return None, "propagated_state_outside_native_wire_bounds"
    return dict(acoustic_anchor_ns=anchor, seed_reference_ns=target,
                original_evidence_ns=solved["available_ns"],
                evidence_available_ns=max(target, solved["available_ns"]), publish_ns=now,
                velocity_body_mps=v, gravity_body_mps2=g, calibrated_uncertainty=False,
                anchor_age_ns=now-anchor, seed_age_ns=now-target, eligible_for_control=False), None


def native_seed_wire(packet):
    return " ".join(str(v) for v in (packet["seed_reference_ns"], packet["evidence_available_ns"], packet["publish_ns"],
                                     *packet["velocity_body_mps"], *packet["gravity_body_mps2"]))


class Shadow(Node):
    def __init__(self, capture, log, boot, until, extra_delay_ms, native_proof=False, *,
                 sector=(old.LO, old.HI), revisit_legs=2, fast_surfels=False):
        super().__init__("stage2_acoustic_startup_shadow")
        old.verify_mount_limits(capture, *sector)
        self.lever, self.basis = old.mount(capture)
        self.log, self.boot, self.until = log, boot, until
        self.delay_ns = extra_delay_ms*1_000_000
        self.sector = sector
        self.fast_surfels = fast_surfels
        self.inputs = Inputs(self.report, revisit_legs=revisit_legs, boot_ns=boot, until_ns=until, sector=sector)
        self.imu, self.pressure = deque(maxlen=2048), deque(maxlen=512)
        self.edges = deque(maxlen=MIN_ACOUSTIC_PAIRS)
        self.fit_job = self.seed_job = self.pending = None
        self.fit_start = self.solve_start = self.held_until = 0
        self.sent = False
        self.accepted_edges = 0
        self.bias = json.loads(BIAS_PATH.read_text())
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pub = self.create_publisher(String, OUT, 8)
        self.native_seed_pub = self.create_publisher(String, NATIVE_SEED, 4) if native_proof else None
        self.native_relative_pub = self.create_publisher(String, NATIVE_RELATIVE, 32) if native_proof else None
        self.native_seed_support_end_ns = 0
        qos = QoSProfile(depth=1024, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, old.SONAR, self.inputs.add_sonar, qos)
        self.create_subscription(Imu, old.IMU, self.on_imu, qos)
        self.create_subscription(FluidPressure, old.PRESSURE, self.on_pressure, qos)
        self.create_subscription(Clock, "/clock", lambda msg: self.inputs.add_clock(old.tick(msg.clock)), qos)
        self.create_timer(.01, self.step)
        self.report("configured", topics=TOPICS, output_topic=OUT, boot_ns=boot, until_ns=until,
                    sector_native_bins=sector, revisit_legs=revisit_legs, fast_surfels=fast_surfels,
                    extra_delay_ms=extra_delay_ms, min_pairs=MIN_ACOUSTIC_PAIRS, native_proof=native_proof,
                    max_warp_s=MAX_WARP_S, max_anchor_age_ns=MAX_ANCHOR_AGE_NS,
                    max_imu_head_ns=MAX_IMU_HEAD_NS, baseline_policy_sha256=fit.POLICY_SHA,
                    fit_sha256=sha256(Path(fit.__file__).read_bytes()).hexdigest(),
                    fast_surfels_sha256=sha256(Path(acoustic_surfels.__file__).read_bytes()).hexdigest() if fast_surfels else None,
                    bias_provenance=self.bias["provenance"])

    def report(self, event, **values):
        self.log.write(json.dumps(dict(event=event, clock_ns=self.inputs.clock, **values), allow_nan=False) + "\n")

    def motion_sample(self, msg, topic, frame):
        if msg.header.frame_id != frame:
            raise RuntimeError(f"wrong simulation sensor frame on {topic}")
        tick = old.tick(msg.header.stamp)
        before = self.inputs.last.get(topic, 0)
        self.inputs.add_motion(topic, msg)
        return tick if tick > before and tick >= self.boot else None

    def on_imu(self, msg):
        tick = self.motion_sample(msg, old.IMU, "bluerov2/imu")
        if tick is not None:
            self.imu.append((tick, metric.xyz(msg.angular_velocity), metric.xyz(msg.linear_acceleration)))
            self.trim(self.imu, tick)

    def on_pressure(self, msg):
        tick = self.motion_sample(msg, old.PRESSURE, "bluerov2/pressure")
        if tick is not None and np.isfinite(msg.fluid_pressure) and msg.fluid_pressure > 0:
            self.pressure.append((tick, msg.fluid_pressure/(1031*G)))
            self.trim(self.pressure, tick)

    @staticmethod
    def trim(queue, tick):
        while len(queue) > 1 and queue[1][0] < tick-HISTORY_NS:
            queue.popleft()

    def imu_at(self, now):
        values = [r for r in self.imu if r[0] <= now]
        if not values:
            return np.array([], dtype=np.int64), np.empty((0, 3)), np.empty((0, 3))
        return tuple(np.asarray(v) for v in zip(*values))

    def finish_fit(self, now):
        pair = self.fit_job.result()
        self.fit_job = None
        pair.update(decision_clock_ns=now, fit_wall_ms=(monotonic_ns()-self.fit_start)/1e6)
        if pair["status"] != "accepted":
            self.report("pair_rejected", **pair)
            return
        if now-pair["available_ns"] > MAX_JOB_AGE_NS:
            self.report("pair_rejected", **dict(pair, status="rejected", reason="front_end_result_stale"))
            return
        if not self.inputs.last_emitted_support_ns < pair["support_first_ns"] <= pair["reference_ns"] < pair["moving_ns"] <= pair["support_last_ns"] <= pair["available_ns"] <= now:
            raise RuntimeError("scan pair reused source data or lacked causal coverage")
        self.inputs.last_emitted_support_ns = pair["support_last_ns"]
        self.edges.append(pair)
        self.accepted_edges += 1
        self.report("pair_ready", **pair)
        if self.native_relative_pub is not None and self.sent:
            if pair["support_first_ns"] <= self.native_seed_support_end_ns:
                raise RuntimeError("post-start acoustic factor reuses seed support")
            packet = wire(pair)
            self.native_relative_pub.publish(String(data=packet))
            self.report("native_relative_published", wire=packet, **pair)
        if len(self.edges) >= MIN_ACOUSTIC_PAIRS and not (self.sent or self.pending or self.seed_job) and now <= self.until:
            self.solve_start = monotonic_ns()
            self.seed_job = self.pool.submit(solve_acoustic, list(self.edges), self.imu_at(now),
                                             [r for r in self.pressure if r[0] <= now],
                                             self.boot, now, self.bias, diagnostic_velocity_scaling=True)

    def try_seed(self, now):
        if self.seed_job is not None and self.seed_job.done():
            result = self.seed_job.result()
            self.seed_job = None
            self.report("seed_solved", fit_wall_ms=(monotonic_ns()-self.solve_start)/1e6, result=result)
            if result["seed"]:
                self.pending = result
                self.held_until = now+self.delay_ns
        if self.pending is None or now < self.held_until:
            return
        if now > self.until:
            result, reason = None, "seed_outside_test_window"
        else:
            result, reason = make_payload(self.pending, self.imu_at(now), self.bias, now)
        if reason in ("waiting_for_causal_evidence", "waiting_for_fresh_imu"):
            return
        if result:
            packet = json.dumps(result, allow_nan=False, sort_keys=True, separators=(",", ":"))
            self.pub.publish(String(data=packet))
            self.report("seed_published", wire=packet, raw_seed=self.pending["seed"], **result)
            if self.native_seed_pub is not None:
                # Last pair can only predate publication. Never seed and factor with the same soundings.
                self.native_seed_support_end_ns = self.edges[-1]["support_last_ns"]
                native_packet = native_seed_wire(result)
                self.native_seed_pub.publish(String(data=native_packet))
                self.report("native_seed_published", wire=native_packet,
                            seed_support_end_ns=self.native_seed_support_end_ns, **result)
            self.sent = True
        else:
            self.report("seed_rejected", reason=reason, acoustic_anchor_ns=self.pending["seed"]["stamp_ns"],
                        age_ns=now-self.pending["seed"]["stamp_ns"])
        self.pending = None

    def step(self, dispatch=True):
        now = self.inputs.clock
        if self.fit_job is not None and self.fit_job.done():
            self.finish_fit(now)
        self.try_seed(now)
        if dispatch and self.fit_job is None:
            job = self.inputs.next_job()
            if job is not None:
                self.fit_start = monotonic_ns()
                self.fit_job = self.pool.submit(evaluate, job, self.lever, self.basis,
                                                max_warp_s=MAX_WARP_S, sector=self.sector,
                                                fast_surfels=self.fast_surfels)

    def close(self):
        self.pool.shutdown(wait=True)
        self.report("shutdown", counts=self.inputs.count, last_source_ns=self.inputs.last,
                    last_clock_ns=self.inputs.clock, accepted_edges=self.accepted_edges, sent=self.sent,
                    pending_pairs=len(self.inputs.pairs), inner_work_pending=bool(self.fit_job or self.seed_job or self.pending))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--boot-ns", required=True, type=int)
    parser.add_argument("--until-ns", required=True, type=int)
    parser.add_argument("--extra-delay-ms", type=int, default=0)
    parser.add_argument("--native-proof", action="store_true", help="emit trial native inputs on an isolated DDS domain")
    a = parser.parse_args()
    if not 0 < a.boot_ns < a.until_ns or not 0 <= a.extra_delay_ms <= 5000:
        parser.error("invalid source-clock window or diagnostic delay")
    if a.native_proof:
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if (os.environ.get("STAGE2_ACOUSTIC_NATIVE") != "1" or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
                or not domain.isdigit() or not 1 <= int(domain) <= 232 or int(domain) == 73):
            parser.error("native-proof topics are only for an explicitly isolated study")
    rclpy.init(args=[])
    stopped = False

    def halt(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, halt)
    signal.signal(signal.SIGTERM, halt)
    with a.trace.open("x", buffering=1) as trace:
        node = Shadow(a.capture, trace, a.boot_ns, a.until_ns, a.extra_delay_ms, a.native_proof)
        try:
            while not stopped and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.04)
        finally:
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
