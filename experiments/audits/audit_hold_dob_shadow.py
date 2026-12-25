"""Audit thrust/odometry coverage and optionally replay a never-armed planar DOB."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from contextlib import closing
from dataclasses import asdict
import json
from math import atan2, cos, hypot, isfinite, sin
from pathlib import Path
import re
import sqlite3
import sys

import numpy as np
import yaml

from audit_hold_smoke_truth import MAX_TRUTH_GAP_NS, NS, TRUTH, decode_odom, read_jsonl, stamp, valid_stamp
from build_hold_thrust_clock import MARKER
from horizontal_dob import AppliedThrustInterval, HorizontalDOB, HorizontalDOBConfig, HorizontalMotion


THRUST = '/bluerov2/thrusters_state'
MAX_THRUST_GAP_NS = 20_000_000  # At most one missing 100 Hz physics publication in a bracket.
PHYSICS_TICK_NS = 10_000_000
EPOCH = 'sealed_single_run_truth'


def read_streams(raw):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from stonefish_ros2.msg import ThrusterState

    files = sorted(raw.glob('*.db3'))
    if not files or not (raw/'metadata.yaml').is_file():
        raise ValueError(f'no sealed SQLite bag at {raw}')
    schemas = {TRUTH: ('nav_msgs/msg/Odometry', Odometry), THRUST: ('stonefish_ros2/msg/ThrusterState', ThrusterState)}
    data = {t: [] for t in schemas}
    for file in files:
        with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro', uri=True)) as db:
            query = ('SELECT t.name,t.type,t.serialization_format,m.data FROM messages m '
                     'JOIN topics t ON t.id=m.topic_id WHERE t.name IN (?,?) ORDER BY m.timestamp,m.id')
            for topic, typ, serialization, blob in db.execute(query, tuple(schemas)):
                target, cls = schemas[topic]
                if typ != target or serialization != 'cdr':
                    raise ValueError(f'invalid recorded schema on {topic}')
                msg = deserialize_message(blob, cls)
                if topic == TRUTH:
                    entry = decode_odom(msg)
                    frames = entry[1].frames
                    if frames[0] != 'world_ned' or frames[1] not in ('bluerov2/odometry','bluerov2/base_link'):
                        raise ValueError(f'unexpected truth odometry frames {frames}')
                else:
                    force = tuple(msg.thrust)
                    if msg.header.frame_id != 'bluerov2' or len(force) != 8 or not all(isfinite(f) for f in force):
                        raise ValueError('expected eight finite signed thrusts in bluerov2 actuator order')
                    entry = stamp(msg), force
                data[topic].append(entry)
    return data[TRUTH], data[THRUST]


def index(rows):
    unique, conflicts = {}, set()
    for t, value in rows:
        if not valid_stamp(t):
            raise ValueError('nonpositive or invalid source stamp in recorded stream')
        if t in unique and unique[t] != value:
            conflicts.add(t)
        unique.setdefault(t, value)
    return unique, conflicts


def stats(values):
    values = list(values)
    if not values:
        return dict(n=0)
    lo, p10, median, p90, hi = np.quantile(values, [0, .10, .50, .90, 1.])
    return dict(n=len(values), min=float(lo), p10=float(p10), median=float(median), p90=float(p90), max=float(hi))


def wrapped(angle):
    return atan2(sin(angle), cos(angle))


def bracket(times, t):
    i = bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return i, i
    if 0 < i < len(times):
        return i-1, i
    return None


def project_force(t, body, motion, times):
    pair = bracket(times, t)
    if pair is None:
        return None
    a, b = (times[i] for i in pair)
    if a not in motion or b not in motion or b-a > MAX_TRUTH_GAP_NS:
        return None
    fraction = (t-a)/(b-a) if b != a else 0.
    yaw = motion[a].yaw_rad+fraction*wrapped(motion[b].yaw_rad-motion[a].yaw_rad)
    c, s = cos(yaw), sin(yaw)
    return np.asarray((c*body[0]-s*body[1],s*body[0]+c*body[1]))


def interval_mean(a, b, times, projected):
    lo, hi = bracket(times, a), bracket(times, b)
    if lo is None or hi is None:
        return None, 'unbracketed_thrust'
    covered = times[lo[0]:hi[1]+1]
    if any(t not in projected for t in covered):
        return None, 'conflict_or_missing_yaw'
    if any(y-x > MAX_THRUST_GAP_NS for x,y in zip(covered, covered[1:])):
        return None, 'thrust_sampling_gap'

    def interpolate_force(t, bounds):
        x, y = (times[i] for i in bounds)
        return projected[x] if y == x else projected[x]+(projected[y]-projected[x])*(t-x)/(y-x)

    points = [(a,interpolate_force(a,lo)), *((t,projected[t]) for t in covered if a<t<b),
              (b,interpolate_force(b,hi))]
    mean = sum((q-p)*(fp+fq)/2 for (p,fp),(q,fq) in zip(points,points[1:]))/(b-a)
    return tuple(float(x) for x in mean), None


def ending_interval_mean(a, b, projected):
    # The scoped bridge timestamps measured thrust at the ending-state sample
    # of the propagation step it just drove. No averaging across future steps.
    if (b-a) % PHYSICS_TICK_NS:
        return None, 'odometry_not_on_native_tick_span'
    stamps = range(a+PHYSICS_TICK_NS,b+1,PHYSICS_TICK_NS)
    if any(t not in projected for t in stamps):
        return None, 'missing_exact_applied_step_or_conflict'
    return tuple(float(x) for x in np.mean([projected[t] for t in stamps],axis=0)), None


def window_bounds(rows, name, seconds):
    if any(r.get('feedback_source') != 'truth' for r in rows):
        raise ValueError('pilot trace not exclusively explicit truth feedback')
    start = next((r['source_ns'] for r in rows if r.get('event') == 'task_started'), None)
    end = next((r['source_ns'] for r in rows if r.get('event') in ('task_finished', 'run_failed')), None)
    if not valid_stamp(start) or not valid_stamp(end) or start >= end:
        return None
    if name == 'hold':
        active = []
        for r in rows:
            if r.get('event') != 'hold_sample' or not start <= r['source_ns'] <= end:
                continue
            if r.get('mode') == 'hold' and r.get('translation_permitted') is True:
                if active and (r.get('lock_stamp_ns') != active[-1].get('lock_stamp_ns')
                               or r['source_ns'] - active[-1]['source_ns'] > 250_000_000):
                    break
                active.append(r)
            elif active:
                break
        if len(active) < 2:
            return None
        start,end = active[0]['source_ns'],active[-1]['source_ns']
    return start, min(end,start+int(seconds*NS)) if seconds else end


def evaluate(truth_rows, thrust_rows, axes, bounds, config, legacy_estimate=False, native_tick=False):
    truth, motion_conflicts = index(truth_rows)
    thrust, force_conflicts = index(thrust_rows)
    tt, ft = sorted(truth), sorted(thrust)
    start,end = bounds
    motion = {}
    for t in tt:
        if t in motion_conflicts:
            continue
        row = truth[t]
        rot = row.rotation
        north,east,_ = rot.apply(row.velocity)
        forward = rot.apply((1.,0.,0.))
        motion[t] = HorizontalMotion(t,EPOCH,(float(north),float(east)),atan2(forward[1],forward[0]))
    projected = {}
    for t in ft:
        if t not in force_conflicts:
            force = project_force(t,np.asarray(thrust[t]) @ axes,motion,tt)
            if force is not None:
                projected[t] = force
    ticks = [t for t in tt if start <= t <= end]
    status, observer_status, intervals, residuals, estimates = Counter(), Counter(), [], [], []
    estimate = native_tick or legacy_estimate
    obs = HorizontalDOB(config)
    if estimate and ticks:
        obs.observe(ticks[0], motion.get(ticks[0]))
    for a,b in zip(ticks,ticks[1:]):
        mean, reject = None, None
        if a not in motion or b not in motion:
            reject = 'conflicting_odometry'
        elif not config.min_interval_ns <= b-a <= config.max_interval_ns:
            reject = 'odometry_sampling_gap'
        elif native_tick:
            mean,reject = ending_interval_mean(a,b,projected)
        else:
            mean,reject = interval_mean(a,b,ft,projected)
        status[reject or ('usable_applied_steps' if native_tick else 'usable_header_bracket')] += 1
        if reject is None:
            intervals.append((b-a)/1e6)
        if estimate:
            value = obs.observe(b,motion.get(b),AppliedThrustInterval(a,b,EPOCH,mean) if mean is not None else None)
            observer_status[value.status] += 1
            if value.status == 'updated':
                residuals.append(value.raw_residual_ne_n)
                estimates.append(value.disturbance_ne_n)
    denominator = max(0,len(ticks)-1)
    selected_force_stamps = [t for t in ft if start<=t<=end]
    axes_stats = lambda pairs: {axis:stats(row[i] for row in pairs) for i,axis in enumerate(('north','east'))}
    label = 'native_tick' if native_tick else 'legacy_debug'
    return dict(bounds_source_ns=list(bounds), duration_source_s=(end-start)/NS,
                bag_motion_messages=len(truth_rows), bag_force_messages=len(thrust_rows),
                bag_force_unique_stamps=len(ft), bag_force_conflicting_stamps=len(force_conflicts),
                window_force_conflicts=sum(t in force_conflicts for t in selected_force_stamps),
                window_force_gap_ms=stats((q-p)/1e6 for p,q in zip(selected_force_stamps,selected_force_stamps[1:])),
                window_motion_gap_ms=stats((q-p)/1e6 for p,q in zip(ticks,ticks[1:])),
                motion_intervals=denominator, interval_bracket_status=dict(status),
                observer_status=dict(observer_status),
                residual_samples_above_compensation_cap=sum(hypot(*xy) > config.max_compensation_n
                                                           for xy in residuals),
                interval_coverage_fraction=len(intervals)/denominator if denominator else None,
                usable_intervals_ms=stats(intervals),
                **{f'{label}_residual_ne_n':axes_stats(residuals),
                   f'{label}_estimate_ne_n':axes_stats(estimates), f'{label}_updates':len(estimates)})


def config_from(snapshot, tau, limit):
    data = yaml.safe_load((snapshot/'dynamics_params.yaml').read_text())
    p = data['/**']['ros__parameters']
    return HorizontalDOBConfig(tuple(float(p['mass']+m) for m in p['added_mass_diag'][:2]),
                               tuple(map(float,p['linear_damping_diag'][:2])),
                               tuple(map(float,p['quad_damping_diag'][:2])),
                               tau,limit,250_000_000,5_000_000,MAX_TRUTH_GAP_NS)


def is_native_tick(run):
    snapshot = run/'config_snapshot'
    provenance = snapshot/'thrust_clock_provenance.json'
    render = json.loads((snapshot/'render_lane.json').read_text())
    if not render.get('thrust_clock_probe') and not provenance.exists():
        return False
    manifest = json.loads(provenance.read_text())
    if not (render.get('thrust_clock_probe') is True and manifest.get('runtime_marker') == MARKER
            and all(re.fullmatch('[0-9a-f]{64}', manifest.get(key,'')) for key in (
                'library_sha256','baseline_library_sha256','probe_source_sha256'))
            and MARKER in (run/'run.log').read_text()):
        raise ValueError('unproven native thrust sample timestamp path')
    return True


def audit(run, window, seconds, tau, limit, estimate):
    summary = json.loads((run/'summary.json').read_text())
    if summary.get('physics_only') is not True or summary.get('feedback_source') != 'truth' or summary.get('capture_complete') is not True:
        raise ValueError('expected a sealed physics-only truth comparison run')
    native_tick = is_native_tick(run)
    clock = 'native physics ending-state tick' if native_tick else 'legacy ROS clock at publication'
    quadrature = 'right-endpoint measured force per completed 100 Hz step' if native_tick else 'legacy stamp trapezoid'
    result = dict(run=str(run),case=summary.get('case'),window=window,task_completed=summary.get('completed') is True,
                  scope='offline diagnostic, truth motion and measured actuator output; DOB never actuated',
                  measured_force_clock=clock, thrust_integration=quadrature,
                  estimation_source_time_qualified=native_tick, legacy_header_diagnostic_enabled=estimate and not native_tick)
    bounds = window_bounds(read_jsonl(run/'pilot.jsonl'),window,seconds)
    if bounds is None:
        return dict(**result,available=False,reason='requested pilot window was not observed')
    sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'stage1/bridge'))
    from wake_node import thruster_geometry

    snapshot = run/'config_snapshot'
    _, axes = thruster_geometry(snapshot/'robot.scn')
    config = config_from(snapshot,tau,limit)
    truth,thrust = read_streams(run/'raw')
    return dict(**result,available=True,config=asdict(config),
                **evaluate(truth,thrust,axes,bounds,config,estimate,native_tick))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--window',choices=('task','hold'),default='task')
    parser.add_argument('--seconds',type=float,help='optional cap from window start to match diagnostic prefixes')
    parser.add_argument('--filter-tau-s',type=float,default=1.)
    parser.add_argument('--max-compensation-n',type=float,default=15.)
    parser.add_argument('--legacy-header-diagnostic',action='store_true',
                        help='emit exploratory estimates despite unqualified thrust timing; never controls')
    parser.add_argument('--out',type=Path,help='new JSON artifact, never overwritten')
    args = parser.parse_args()
    if args.seconds is not None and (not isfinite(args.seconds) or args.seconds<=0):
        parser.error('--seconds must be positive and finite')
    try:
        report = audit(args.run,args.window,args.seconds,args.filter_tau_s,args.max_compensation_n,
                       args.legacy_header_diagnostic)
        encoded = json.dumps(report,indent=2,allow_nan=False)+'\n'
        if args.out:
            with args.out.open('x') as stream:
                stream.write(encoded)
        else:
            print(encoded,end='')
    except (ImportError, KeyError, OSError, ValueError, TypeError, sqlite3.Error) as error:
        parser.exit(2,f'{parser.prog}: {error}\n')


if __name__ == '__main__':
    main()
