"""Replay a physically supported T2 capture with only recorded IMU and sonar packets."""

import argparse
from contextlib import closing
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from replay_t2_causal_xy import IMU, SONAR, stamp, vec
from replay_t2_fixture_inertial import supported_attitude
from t2_acoustic_inertial_shadow import load_rows, parse_pair
from t2_causal_xy import CausalXY, MAX_IMU_STEP, NS


def task_times(source):
    capture = json.loads((source / "summary.json").read_text())
    events = [json.loads(line) for line in (source / "pilot.jsonl").read_text().splitlines()]

    def one(kind):
        tick, = [e["source_ns"] for e in events if e["event"] == kind and e["feedback_source"] == "svin2"]
        return tick

    begin, release, end = (one(k) for k in ("task_started", "support_release_requested", "task_finished"))
    audit = capture.get("bench_pin_source_audit") or {}
    if (capture.get("case") != "T2" or capture.get("feedback_source") != "svin2"
            or not all(capture.get(k) is True for k in ("completed", "capture_complete", "trial_run_completed"))
            or capture.get("startup") != "physically supported in both arms; released by service after admissible feedback"
            or audit.get("strictly_before_release") is not True
            or audit.get("support_release_requested_ns") != release
            or not 0 <= begin - release <= 100_000_000 or not begin < end):
        raise ValueError("requires a completed T2 with its original verified supported release")
    return begin, release, end


def bag_rows(db):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    query = """SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
    WHERE t.name IN (?,?) ORDER BY m.timestamp,m.id"""
    for topic, data in db.execute(query, (IMU, SONAR)):
        if topic == SONAR:
            yield parse_pair(deserialize_message(data, String).data)
        else:
            msg = deserialize_message(data, Imu)
            if msg.header.frame_id != "bluerov2/imu":
                raise ValueError("expected original measured body-aligned FRD IMU")
            yield stamp(msg), np.asarray(vec(msg.angular_velocity)), np.asarray(vec(msg.linear_acceleration))


def propagate(rows, begin, release, end, record):
    engine = CausalXY(begin, record)
    warm, states, q = [], [], None
    previous_tick, previous_gyro, bias = None, None, None
    for row in rows:
        if not isinstance(row, tuple):
            engine.feed_pair(row)
            continue
        tick, gyro, accel = row
        if tick > end:
            break
        if previous_tick is not None and not 0 < tick - previous_tick <= MAX_IMU_STEP:
            raise ValueError("unbridged standalone source IMU gap")
        if tick < begin:
            if release - 3 * NS <= tick < release - NS // 4:
                warm.append((gyro, accel))
        else:
            if q is None:
                if not warm:
                    raise ValueError("missing stationary IMU support for gravity and gyro bias")
                g, a = zip(*warm)
                q, bias = supported_attitude(g,a)
            if previous_tick is None:
                raise ValueError("the first task IMU requires its predecessor")
            q = q * Rotation.from_rotvec((previous_gyro + gyro - 2*bias) *
                                         (.5*(tick-previous_tick)/NS))
            engine.feed_attitude(tick, q.as_quat())
            sample = engine.feed_imu(tick, gyro-bias, accel)
            if sample is None:
                raise ValueError("standalone IMU sample did not propagate")
            states.append(sample)
        previous_tick, previous_gyro = tick, gyro
    if not states or end-states[-1].tick > MAX_IMU_STEP:
        raise ValueError("source IMU ends before the completed task")
    return states,bias,len(warm),engine.updates


def coverage(stamps, fresh, begin, end):
    intervals = zip(stamps, [*stamps[1:],end], fresh)
    gaps, fresh_ns, cursor = [], 0, begin
    for tick,next_tick,valid in intervals:
        if valid:
            gaps.append(tick-cursor)
            fresh_ns += next_tick-tick
            cursor = next_tick
    return dict(fresh_duration_s=fresh_ns/NS, longest_unsupported_s=max([*gaps,end-cursor])/NS)


def open_original(source):
    bag, = (source / "raw").glob("*.db3")
    return sqlite3.connect(bag.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)


def run(source, out):
    begin,release,end = task_times(source)
    failed = out.with_name(out.name + "_failed")
    if out.exists() or failed.exists():
        raise ValueError("retain prior successes and failures, choose a fresh output")
    out.mkdir(parents=True)
    shutil.copy2(__file__, out / "replay_t2_supported_raw_xy.py")
    try:
        with closing(open_original(source)) as db, (out/"acoustic_events.jsonl").open("x") as events:
            def record(kind, **values):
                events.write(json.dumps(dict(event=kind,**values),allow_nan=False)+"\n")
            samples,bias,warm_count,updates = propagate(bag_rows(db),begin,release,end,record)
        with (out/"xy.csv").open("x",newline="") as csv_file:
            writer = csv.writer(csv_file)
            writer.writerow(("source_ns","imu_x","imu_y","sonar_x","sonar_y","fresh_acoustic"))
            writer.writerows((s.tick,*s.imu_only_position,*s.position,s.recent_acoustic) for s in samples)
        fresh = [s.recent_acoustic for s in samples]
        report = dict(passed=True,capture=str(source),task_start_ns=begin,task_end_ns=end,
                      physical_support_release_ns=release,stationary_samples=warm_count,
                      stationary_gyro_bias_rad_s=bias.tolist(),samples=len(samples),fresh_samples=sum(fresh),
                      accepted_acoustic_updates=updates,trace_sha256=sha256((out/"xy.csv").read_bytes()).hexdigest(),
                      **coverage([s.tick for s in samples],fresh,begin,end),
                      scope="standalone shadow, recorded receipt order; no ROS or flight-control output",
                      native_attitude_used=False,truth_input_used=False)
    except (OSError,ValueError,sqlite3.Error) as error:
        (out/"summary.json").write_text(json.dumps(dict(passed=False, reason=str(error)))+"\n")
        out.rename(failed)
        raise
    (out/"summary.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report


def score(source,out):
    from nav_msgs.msg import Odometry

    report = json.loads((out/"summary.json").read_text())
    if (not report.get("passed") or Path(report["capture"]) != source
            or report["truth_input_used"] or report["native_attitude_used"]
            or sha256((out/"xy.csv").read_bytes()).hexdigest() != report["trace_sha256"]):
        raise ValueError("expected completed IMU/sonar-only diagnostic of this capture")
    with (out/"xy.csv").open() as csv_file:
        rows = list(csv.DictReader(csv_file))
    ticks = np.array([int(r["source_ns"]) for r in rows],dtype=np.int64)
    fresh = np.array([r["fresh_acoustic"]=="True" for r in rows])
    with closing(open_original(source)) as db:
        gt = [m for _,m in load_rows(db,"/bluerov2/odometry",Odometry)]
    if any((m.header.frame_id,m.child_frame_id)!=("world_ned","bluerov2/odometry") for m in gt):
        raise ValueError("expected original NED scoring reference")
    times = np.array([stamp(m) for m in gt],dtype=np.int64)
    if not len(times) or not np.all(np.diff(times)>0) or not times[0] <= ticks[0] <= ticks[-1] <= times[-1]:
        raise ValueError("original truth does not strictly bracket the diagnostic")
    origin = ticks[0]
    rotations = [m.pose.pose.orientation for m in gt]
    yaw_ref = Slerp((times-origin).astype(float),Rotation.from_quat(
        [[q.x,q.y,q.z,q.w] for q in rotations]))(0.).apply([1.,0.,0.])
    c,s = yaw_ref[:2]/np.linalg.norm(yaw_ref[:2])
    transform = np.array([[c,s],[s,-c]])
    actual = np.array([vec(m.pose.pose.position)[:2] for m in gt])
    target = np.column_stack([np.interp(ticks-origin,times-origin,dim) for dim in actual.T])
    target -= target[0]
    result = {}
    for mode in ("imu","sonar"):
        pos = np.array([[float(r[f"{mode}_x"]),float(r[f"{mode}_y"])] for r in rows])
        err = np.linalg.norm((pos-pos[0])@transform.T-target,axis=1)
        result[mode] = dict(full_rms_m=float(np.sqrt(np.mean(err**2))),
                            fresh_rms_m=float(np.sqrt(np.mean(err[fresh]**2))) if fresh.any() else None)
    relative_coverage = dict(samples=len(ticks),fresh_samples=int(fresh.sum()))
    result = dict(**relative_coverage,truth_used_only_after_trace=True,scores=result)
    with (out/"truth_score.json").open("x") as f:
        json.dump(result,f,indent=2,allow_nan=False)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("step",choices=("run","score"))
    p.add_argument("capture",type=Path)
    p.add_argument("out",type=Path)
    args = p.parse_args()
    execute = run if args.step=="run" else score
    print(json.dumps(execute(args.capture.resolve(),args.out.resolve()),indent=2,allow_nan=False))
