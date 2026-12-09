"""Causal, opt-in Ping360 ROS 2 front end for the existing short-sector fitter."""

from bisect import bisect_left, bisect_right
from collections import deque
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
import argparse
import importlib.util
import json
from pathlib import Path
import signal
from xml.etree import ElementTree
from time import monotonic_ns

import numpy as np
import rclpy
from scipy.stats import chi2
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure, Imu, LaserScan
from std_msgs.msg import String

from acoustic_surfels import FastSurfels


SOLVER = (Path(__file__).resolve().parents[1] / "evidence/phase2/msis-front-startup-20261208"
          / "acoustic-velocity/estimate_velocity.py")
spec = importlib.util.spec_from_file_location("ping360_frozen_fit", SOLVER)
fit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fit)
old = fit.old
OUT = "/stage2_acoustic/relative_xy"
WAIT_NS = 250_000_000
MAX_HISTORY_NS = 12 * old.NS
MAX_JOB_AGE_NS = 500_000_000
SIM_GYRO_COV = np.eye(3)*1e-6  # Observed source model of the 50 Hz simulator.
PINNED_PREFIX_NS = 3 * old.NS


class Inputs:
    """Maintain only observed, strictly ordered sensor data and native traversal endpoints."""

    def __init__(self, report, *, revisit_legs=1, boot_ns=0, until_ns=None, sector=(old.LO, old.HI),
                 beam_parser=None):
        self.report = report
        self.beam_parser = beam_parser or old.native_rows
        self.clock = 0
        self.sonar = []
        if revisit_legs not in (1, 2):
            raise ValueError("only adjacent and single-skip mechanical scan pairs are supported")
        self.lo, self.hi = sector
        if not -199 <= self.lo < self.hi <= 199 or self.hi-self.lo < old.HI-old.LO:
            raise ValueError("unsupported native scan bounds")
        self.revisit_legs, self.boot_ns, self.until_ns = revisit_legs, boot_ns, until_ns
        self.previous = deque(maxlen=revisit_legs)
        self.pairs = deque()
        self.imu, self.pressure = deque(), deque()
        self.last = {}
        self.count = {}
        self.traversals = 0
        self.last_emitted_support_ns = 0

    def ordered(self, topic, stamp):
        if stamp <= self.last.get(topic, 0):
            self.report("discarded_sample", topic=topic, stamp_ns=stamp, reason="nonincreasing_source_time")
            return False
        self.last[topic] = stamp
        self.count[topic] = self.count.get(topic, 0) + 1
        return True

    def add_clock(self, stamp):
        if stamp < self.clock:
            raise RuntimeError("original ROS clock went backwards during streaming replay")
        self.clock = stamp
        self.count["/clock"] = self.count.get("/clock", 0) + 1

    def add_motion(self, topic, msg):
        stamp = old.tick(msg.header.stamp)
        if not self.ordered(topic, stamp):
            return
        q = self.imu if topic == old.IMU else self.pressure
        q.append((stamp, msg))
        while len(q) > 2 and (q[1][0] < stamp - MAX_HISTORY_NS or len(q) > 2048):
            q.popleft()

    def add_sonar(self, msg):
        stamp = old.tick(msg.header.stamp)
        if not self.ordered(old.SONAR, stamp):
            return
        try:
            row = self.beam_parser([msg])[0]
            self.add_beam(row)
        except ValueError as exc:
            self.sonar.clear()
            self.previous.clear()
            self.report("discarded_sample", topic=old.SONAR, stamp_ns=stamp, reason=str(exc))

    def add_beam(self, row):
        index = row["bearing_bin"]
        edge = index in (self.lo, self.hi)
        if not self.lo <= index <= self.hi:
            raise ValueError("unexpected mechanical sector")
        if self.sonar:
            self.sonar.append(row)
            if edge:
                (meta, rows), = old.select_traversals(self.sonar, self.lo, self.hi)[0]
                meta["scan_id"] = f"scan_{self.traversals}"
                self.traversals += 1
                self.report("traversal", **meta)
                if len(self.previous) == self.revisit_legs:
                    if len(self.pairs) >= 4:
                        a, b = self.pairs.popleft()
                        self.report("rejected", **describe(a, b), reason="candidate_queue_full")
                    self.pairs.append((self.previous[0], (meta, rows)))
                self.previous.append((meta, rows))
            elif len(self.sonar) > self.hi - self.lo + 1:
                self.sonar.clear()
                self.previous.clear()
                self.report("discarded_sample", topic=old.SONAR, stamp_ns=row["stamp_ns"],
                            reason="missing_native_turnaround")
        if edge:
            self.sonar = [row]

    def next_job(self):
        while self.pairs:
            first, last = self.pairs[0]
            request = describe(first, last)
            end = request["support_last_ns"]
            if end > self.clock:
                return None
            a, b = first[0], last[0]
            if a["start_ns"] < self.boot_ns or (self.until_ns is not None and end > self.until_ns):
                self.pairs.popleft()
                continue
            same_direction = a["direction"] == b["direction"]
            if a["status"] != "native_ready" or b["status"] != "native_ready" or same_direction != (self.revisit_legs == 2):
                reason = "invalid_or_unopposed_native_traversal" if self.revisit_legs == 1 else "invalid_or_not_same_direction"
                self.report("rejected", **request, reason=reason)
                self.pairs.popleft()
                continue
            imu, power = list(self.imu), list(self.pressure)
            ti, tp = [p[0] for p in imu], [p[0] for p in power]
            cut_i, cut_p = bisect_left(ti, end), bisect_left(tp, end)
            if (cut_i == len(ti) or cut_p == len(tp) or max(ti[cut_i], tp[cut_p]) > self.clock
                    or (self.until_ns is not None and max(ti[cut_i], tp[cut_p]) > self.until_ns)):
                if self.clock - end <= WAIT_NS:
                    return None
                self.report("rejected", **request, reason="missing_causal_imu_or_pressure_closing_bracket")
                self.pairs.popleft()
                continue
            self.pairs.popleft()
            open_ns = request["native_start_ns"]
            imu = [p[1] for p in imu[max(0, bisect_right(ti, open_ns)-1):cut_i+1]]
            power = power[max(0, bisect_right(tp, open_ns)-1):cut_p+1]
            request.update(available_ns=max(end, ti[cut_i], tp[cut_p]),
                           submitted_clock_ns=self.clock)
            return first, last, request, imu, power, self.last_emitted_support_ns
        return None


def describe(first, last):
    a, b = first[0], last[0]
    return dict(reference_id=a["scan_id"], moving_id=b["scan_id"], reference_ns=a["anchor_ns"],
                moving_ns=b["anchor_ns"], native_start_ns=a["start_ns"], support_last_ns=b["end_ns"])


def sim_gyro_calibration(imu, first_ns):
    # The configured physical fixture is held >=6s. Exclude the first .5 s of
    # its 3 s native pinned prefix; this never estimates bias during free motion.
    rows = [m for m in imu if first_ns+500_000_000<=old.tick(m.header.stamp)<first_ns+PINNED_PREFIX_NS]
    if len(rows)<110 or not all(np.allclose(np.reshape(m.angular_velocity_covariance,(3,3)),
                                           SIM_GYRO_COV,rtol=1e-6,atol=1e-12) for m in rows):
        return None
    g = np.array([(m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z) for m in rows])
    if not np.isfinite(g).all():
        return None
    noise2 = max(1e-6,float(np.linalg.eigvalsh(np.cov(g.T))[-1]))
    return float(np.linalg.norm(g.mean(axis=0))), noise2, len(rows)


def integrated_weights(t, start, end):
    start,end=sorted((start,end))
    if start<t[0] or end>t[-1]:
        raise ValueError('unbracketed IMU integration')
    step=np.diff(t)
    mask=(t[:-1]<end)&(t[1:]>start)
    i=np.flatnonzero(mask)
    left=np.maximum(start,t[i])-t[i]
    right=np.minimum(end,t[i+1])-t[i]
    second=(right**2-left**2)/(2*step[i])
    w=np.zeros(len(t))
    w[i]+=right-left-second
    w[i+1]+=second
    return w


def sim_rotation_point_bound(imu, common, anchor, lever, calibration):
    base=old.tick(imu[0].header.stamp)
    t=(np.array([old.tick(m.header.stamp) for m in imu],dtype=np.int64)-base)/old.NS
    if np.any(np.diff(t)<=0) or not all(np.allclose(np.reshape(m.angular_velocity_covariance,(3,3)),
                                                    SIM_GYRO_COV,rtol=1e-6,atol=1e-12) for m in imu):
        return None
    bias,noise2,n=calibration
    start=(anchor-base)/old.NS
    q=np.sqrt(chi2.ppf(1-.01/sum(map(len,common)),df=3))
    pair=0.
    lever_radius=np.linalg.norm(lever)
    for leg in common:
        endpoints=[]
        for beam in leg:
            if beam['range_m'] is None:
                continue
            end=(beam['stamp_ns']-base)/old.NS
            dt=abs(end-start)
            w=integrated_weights(t,start,end)
            theta=bias*dt+q*np.sqrt(noise2*(w@w+dt**2/n))
            endpoints.append(2*(beam['range_m']+lever_radius)*np.sin(.5*theta))
        if not endpoints:
            return None
        pair+=max(endpoints)
    return float(pair)


def evaluate(job, lever, basis, *, max_warp_s=None, sector=(old.LO, old.HI), fast_surfels=False,
             verified_sim_gyro=None, velocity_fitter=None):
    first, last, doc, imu, power, consumed_ns = job
    a, b = first[0], last[0]
    samples = [[r for r in leg if r["stamp_ns"] > consumed_ns] for _, leg in (first, last)]
    if not all(samples):
        return dict(doc, status="rejected", reason="overlap_with_previously_emitted_sweep")
    ticks = [old.tick(m.header.stamp) for m in imu]
    try:
        common, bins = fit.common.common_beams(*samples, ticks[0], ticks[-1])
        if len(bins) < sector[1]-sector[0]+1-fit.common.POLICY['maximum_omitted_boundary_bins_per_pair']:
            raise ValueError('insufficient_common_native_imu_coverage')
        power = ([t for t, _ in power], [msg.fluid_pressure for _, msg in power])
        projections = [fit.common.project(rows, meta, imu, ticks, power, lever, basis)[0]
                       for rows, meta in zip(common, (a, b))]
        doc = dict(doc, support_first_ns=min(rows[0]["stamp_ns"] for rows in common),
                   common_bins=len(bins), opening_beam_excluded=first[0]["start_ns"] <= consumed_ns,
                   projections=projections)
        if any(p["status"] != "projection_ready" for p in projections):
            return dict(doc, status="rejected", reason="no_valid_common_projection")
        mids = [a["anchor_ns"], b["anchor_ns"]]
        geometry, yaw, _ = fit.joint_beam_geometry(common, mids, imu, lever, basis, max_window_s=max_warp_s)
        kwargs = {'surfels': lambda p, i: FastSurfels(p, i, old.POLICY['surfel'])} if fast_surfels else {}
        if verified_sim_gyro is not None:
            kwargs['imu_rotation_point_bound_m'] = sim_rotation_point_bound(imu, common, mids[0], lever, verified_sim_gyro)
        dt = (mids[1]-mids[0])/old.NS
        solve = velocity_fitter or fit.fit
        result = solve(geometry, dt, yaw, **kwargs)
        if result.get('conditioned_on_imu_rotation') and result['status']=='accepted':
            # Stress the same sensor sequence, not independent beam errors.
            # A numerically sharp XY solution is not enough if a coherent,
            # plausible gyro bias switches the optimization basin.
            bias,noise2,n=verified_sim_gyro
            q=np.sqrt(chi2.ppf(1-.01/sum(map(len,common)),df=3))
            drift=bias+q*np.sqrt(noise2/n)
            center=np.array([result['T_reference_moving'][k] for k in ('x_m','y_m')])
            shifts=[]
            for sign in (-1,1):
                perturbed=deepcopy(imu)
                for sample in perturbed:
                    sample.angular_velocity.z += sign*drift
                moved,turned,_=fit.joint_beam_geometry(common, mids, perturbed, lever, basis, max_window_s=max_warp_s)
                check=solve(moved,dt,turned,**kwargs)
                if check['status']!='accepted':
                    return dict(doc,status="rejected",reason="imu_rotation_stress_failed",perturbation_reason=check['reason'])
                shifted=np.array([check['T_reference_moving'][k] for k in ('x_m','y_m')])
                shifts.append(float(np.linalg.norm(shifted-center)))
            if max(shifts)>fit.R['ambiguity_translation_m']:
                return dict(doc,status="rejected",reason="imu_rotation_stress_ambiguous",perturbation_shifts_m=shifts)
            result['coherent_yaw_stress_shifts_m']=shifts
        return dict(doc, **result)
    except (ValueError, IndexError) as exc:
        return dict(doc, status="rejected", reason=str(exc))


def wire(result):
    q = result["T_reference_moving"]
    ticks = [result[k] for k in ("reference_ns", "moving_ns", "available_ns",
                                "support_first_ns", "support_last_ns")]
    ref, moving, available, first, last = ticks
    if not 0 < first <= ref < moving <= last <= available:
        raise ValueError("invalid published acoustic source ordering")
    return " ".join([*(str(v) for v in ticks), format(q["x_m"], ".17g"), format(q["y_m"], ".17g")])


class Frontend(Node):
    def __init__(self, calibration, output, *, sector=(old.LO, old.HI), condition_on_sim_rotation=False):
        super().__init__("stage2_ping360_stream")
        old.verify_mount_limits(calibration, *sector)
        self.lever, self.basis = old.mount(calibration)
        self.log = output.open("x", buffering=1)
        self.inputs = Inputs(self.report, sector=sector)
        self.sector = sector
        self.condition_on_sim_rotation = condition_on_sim_rotation
        self.verified_sim_gyro = None
        self.sim_gyro_checked = False
        if condition_on_sim_rotation:
            world=ElementTree.parse(calibration/'config_snapshot/world.scn')
            fixture=world.find(".//glue[@name='stage2_comparison_support']")
            if fixture is None or fixture.get('activated')!='true':
                raise ValueError('IMU-conditioned acoustics need the verified initially pinned simulation fixture')
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.work = None
        self.started_wall = 0
        self.pub = self.create_publisher(String, OUT, 32)
        qos = QoSProfile(depth=1024, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscribers = [
            self.create_subscription(LaserScan, old.SONAR, self.inputs.add_sonar, qos),
            self.create_subscription(Imu, old.IMU, lambda msg: self.inputs.add_motion(old.IMU,msg), qos),
            self.create_subscription(FluidPressure, old.PRESSURE,
                                     lambda msg: self.inputs.add_motion(old.PRESSURE,msg), qos),
            self.create_subscription(Clock, "/clock", lambda msg: self.inputs.add_clock(old.tick(msg.clock)), qos)
        ]
        self.create_timer(.01, self.step)
        self.report("configured", policy_sha256=fit.POLICY_SHA, sector_native_bins=list(sector), condition_on_sim_rotation=condition_on_sim_rotation,
                    topics=[old.SONAR, old.IMU, old.PRESSURE, "/clock"], output_topic=OUT)

    def report(self, event, **data):
        self.log.write(json.dumps(dict(event=event, **data), allow_nan=False, separators=(",",":")) + "\n")

    def step(self, dispatch=True):
        if self.condition_on_sim_rotation and not self.sim_gyro_checked and self.inputs.imu:
            first=self.inputs.imu[0][0]
            if self.inputs.imu[-1][0]>=first+PINNED_PREFIX_NS:
                self.sim_gyro_checked=True
                self.verified_sim_gyro=sim_gyro_calibration([m for _,m in self.inputs.imu],first)
                self.report("sim_gyro_condition", source_start_ns=first,
                            source_cutoff_ns=first+PINNED_PREFIX_NS, calibration=self.verified_sim_gyro)
        if self.work is not None:
            if not self.work.done():
                return
            r = self.work.result()
            self.work = None
            r.update(decision_clock_ns=self.inputs.clock,
                     fit_wall_ms=(monotonic_ns()-self.started_wall)/1e6)
            if r["status"] != "accepted":
                self.report("rejected", **r)
            elif self.inputs.clock - r["available_ns"] > MAX_JOB_AGE_NS:
                self.report("rejected", **dict(r, status="rejected", reason="front_end_result_stale"))
            else:
                packet = wire(r)
                self.pub.publish(String(data=packet))
                self.inputs.last_emitted_support_ns = r["support_last_ns"]
                self.report("published", **r, wire=packet)
        job = self.inputs.next_job() if dispatch else None
        if job is not None:
            self.started_wall = monotonic_ns()
            self.work = self.pool.submit(evaluate, job, self.lever, self.basis, sector=self.sector,
                                         fast_surfels=self.sector != (old.LO, old.HI),
                                         verified_sim_gyro=self.verified_sim_gyro)

    def close(self):
        self.pool.shutdown(wait=True)
        self.step(dispatch=False)
        self.report("shutdown", counts=self.inputs.count, last_source_ns=self.inputs.last,
                    last_clock_ns=self.inputs.clock, pending_pairs=len(self.inputs.pairs))
        self.log.close()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("calibration_capture", type=Path, help="Only config_snapshot/robot.scn is read")
    cli.add_argument("new_trace", type=Path)
    cli.add_argument("--sector", nargs=2, type=int, default=(old.LO, old.HI),
                     metavar=("LOW_BIN", "HIGH_BIN"), help="native inclusive 0.9 degree bin bounds")
    cli.add_argument('--condition-on-sim-rotation',action='store_true')
    a = cli.parse_args()
    rclpy.init(args=[])
    stop = False

    def halt(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, halt)
    signal.signal(signal.SIGTERM, halt)
    frontend = Frontend(a.calibration_capture, a.new_trace, sector=tuple(a.sector),
                        condition_on_sim_rotation=a.condition_on_sim_rotation)
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(frontend, timeout_sec=.05)
    finally:
        frontend.close()
        frontend.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
