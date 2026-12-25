"""Audit an isolated B0 SVIn2 smoke from sealed files, never live truth."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_left
from contextlib import closing
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation

from hold_smoke_topics import JOY_TOPIC


NS = 1_000_000_000
MAX_TRUTH_GAP_NS = 40_000_000
MAX_FEEDBACK_AGE_NS = 250_000_000
TRUTH = '/bluerov2/odometry'
NATIVE = '/stage2_vio/okvis_odometry'
NATIVE_STATUS = '/stage2_vio/stage2_state_quality'
ADMITTED = '/stage2/feedback/odometry'
ADMITTED_STATUS = '/stage2/feedback/status'
ROUTER = 'stage2_feedback_contract'
PILOT = 'stage2_comparison_pilot'
RECORDER = 'rosbag2_recorder'
LOCAL_FRAMES = ('local_ned', 'bluerov2/base_link')


@dataclass(frozen=True)
class Odom:
    frames: tuple[str, str]
    position: tuple[float, float, float]
    orientation: tuple[float, float, float, float]
    velocity: tuple[float, float, float]

    @property
    def rotation(self):
        return Rotation.from_quat(self.orientation)


def valid_stamp(value):
    return type(value) is int and value > 0


def close_vector(observed, expected):
    return (isinstance(observed,(tuple,list)) and len(observed)==len(expected)
            and all(type(x) in (int,float) and math.isfinite(x) for x in observed)
            and np.allclose(observed,expected,rtol=0,atol=1e-8))


def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def stamp(msg):
    value = msg.header.stamp
    return value.sec * NS + value.nanosec


def xyz(point):
    return point.x, point.y, point.z


def decode_odom(msg):
    pose, twist = msg.pose.pose, msg.twist.twist
    q = pose.orientation
    row = Odom((msg.header.frame_id, msg.child_frame_id), xyz(pose.position),
               (*xyz(q), q.w), xyz(twist.linear))
    if (not np.isfinite((*row.position, *row.orientation, *row.velocity)).all()
            or abs(np.linalg.norm(row.orientation) - 1) > 1e-3):
        raise ValueError('nonfinite or denormalized bag odometry')
    return stamp(msg), row


def bag_streams(raw):
    # No ROS node, publisher, subscriber or replay may be created by the auditor.
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Joy
    from std_msgs.msg import String
    from rclpy.serialization import deserialize_message

    schemas = {name: ('nav_msgs/msg/Odometry', Odometry) for name in (TRUTH,NATIVE,ADMITTED)}
    schemas.update({name: ('std_msgs/msg/String', String) for name in (NATIVE_STATUS,ADMITTED_STATUS)})
    schemas[JOY_TOPIC] = ('sensor_msgs/msg/Joy', Joy)
    data = {topic: [] for topic in schemas}
    files = sorted(raw.glob('*.db3'))
    if not files or not (raw / 'metadata.yaml').is_file():
        raise ValueError(f'no sealed SQLite bag at {raw}')
    placeholders = ','.join('?' for _ in schemas)
    sql = ('SELECT t.name,t.type,t.serialization_format,m.data FROM messages m '
           f'JOIN topics t ON t.id=m.topic_id WHERE t.name IN ({placeholders}) '
           'ORDER BY m.timestamp,m.id')
    for file in files:
        with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro', uri=True)) as db:
            for topic, ros_type, serialization, blob in db.execute(sql, tuple(schemas)):
                expected, cls = schemas[topic]
                if (ros_type, serialization) != (expected, 'cdr'):
                    raise ValueError(f'unexpected recorded schema on {topic}: {ros_type}/{serialization}')
                msg = deserialize_message(blob, cls)
                if cls is Odometry:
                    item = decode_odom(msg)
                elif cls is Joy:
                    item = stamp(msg), tuple(msg.axes)
                else:
                    item = json.loads(msg.data)
                    if not isinstance(item,dict):
                        raise ValueError(f'expected JSON object on {topic}')
                data[topic].append(item)
    return data


def index_samples(rows):
    indexed = {}
    for t, value in rows:
        if not valid_stamp(t) or (t in indexed and indexed[t] != value):
            raise ValueError('nonpositive or conflicting duplicate source stamp in bag')
        indexed[t] = value
    return indexed


def check_graph(graph):
    def names(topic, direction):
        return [x['node'] for x in graph.get(topic, {}).get(direction, [])]

    return dict(
        truth_recorder_only=names(TRUTH,'subscribers') == [RECORDER]
            and names(TRUTH,'publishers') == ['stonefish_simulator'],
        estimator_feeds_router=names(NATIVE,'publishers') == ['okvis_node']
            and ROUTER in names(NATIVE,'subscribers'),
        pilot_uses_routed_odometry=names(ADMITTED,'publishers') == [ROUTER]
            and PILOT in names(ADMITTED,'subscribers'),
        pilot_uses_routed_status=names(ADMITTED_STATUS,'publishers') == [ROUTER]
            and PILOT in names(ADMITTED_STATUS,'subscribers'),
    )


def valid_router_status(status):
    return (status.get('feedback_source') == 'svin2'
            and status.get('truth_comparison') is False
            and status.get('time_status') == 'valid'
            and status.get('horizontal_valid') is True
            and status.get('reason') == 'selected_source_admitted'
            and status.get('frame_id') == LOCAL_FRAMES[0]
            and status.get('child_frame_id') == LOCAL_FRAMES[1]
            and isinstance(status.get('clock_map_id'),str) and bool(status['clock_map_id'])
            and status.get('covariance_source') not in (None,'','explicit_simulator_truth_comparison')
            and status.get('sample_time_session_ns') == status.get('source_ns'))


def prove_controller_source(samples, streams, router_rows, graph):
    native, admitted = [index_samples(streams[k]) for k in (NATIVE,ADMITTED)]
    native_valid = {r.get('source_ns') for r in streams[NATIVE_STATUS]
                    if r.get('horizontal_valid') is True}
    statuses = {r['source_ns']: r for r in streams[ADMITTED_STATUS] if valid_router_status(r)}
    configured = [r for r in router_rows if r.get('event') == 'configured']
    config_ok = (len(configured) == 1 and configured[0].get('feedback_source') == 'svin2'
                 and configured[0].get('truth_comparison') is False
                 and configured[0].get('odom_input') == NATIVE
                 and configured[0].get('status_input') == NATIVE_STATUS
                 and configured[0].get('require_source_status') is True)
    graph_checks = check_graph(graph)
    truth_status = sum(r.get('truth_comparison') is True or r.get('feedback_source') == 'truth'
                       for r in streams[ADMITTED_STATUS])
    source_errors = {}
    datum = {}

    def fail(reason, tick):
        entry = source_errors.setdefault(reason,dict(count=0,first_source_ns=tick))
        entry['count'] += 1

    def admitted_pair(t, epoch):
        o, n, s = admitted.get(t), native.get(t), statuses.get(t)
        if not (o and n and s and t in native_valid and s['clock_map_id'] == epoch):
            return None
        if o.frames != LOCAL_FRAMES or n.frames != ('world','world'):
            return None
        return o, n

    stamps = set()
    last_tick = 0
    for row in samples:
        tick, source, epoch = row.get('source_ns'), row.get('pose_stamp_ns'), row.get('feedback_epoch')
        if not valid_stamp(tick) or tick <= last_tick:
            fail('invalid_controller_clock', tick)
            continue
        last_tick = tick
        if row.get('feedback_source') != 'svin2':
            fail('non_svin2_controller_row', tick)
            continue
        if not valid_stamp(source) or not 0 <= tick - source <= MAX_FEEDBACK_AGE_NS:
            fail('stale_or_unstamped_controller_pose', tick)
            continue
        pair = admitted_pair(source, epoch)
        if pair is None:
            fail('controller_pose_missing_exact_admitted_and_native_pair', tick)
            continue
        o,n = pair
        rot = o.rotation
        yaw = rot.as_euler('xyz')[2]
        c,s = math.cos(yaw),math.sin(yaw)
        u,v,_ = o.velocity
        if (not close_vector(row.get('ne_m'),o.position[:2])
                or not close_vector(row.get('velocity_ne_mps'),(c*u-s*v,s*u+c*v))):
            fail('controller_values_differ_from_admitted_odometry', tick)
            continue
        # Same stamp alone does not prove source identity. Independently
        # reconstruct the rigid native-to-local mapping within each epoch
        # and transform the native world velocity to the admitted body frame.
        native_rot = n.rotation
        mapping, p0, n0 = datum.setdefault(
            epoch,(rot * native_rot.inv(), np.asarray(o.position),np.asarray(n.position)))
        raw_vel = native_rot.inv().apply(n.velocity)
        delta = mapping.apply(np.asarray(n.position)-n0)
        if (not np.allclose(o.position,p0+delta,rtol=0,atol=1e-7)
                or (rot.inv() * mapping * native_rot).magnitude() > 1e-7
                or not np.allclose(o.velocity,raw_vel,rtol=0,atol=1e-7)):
            fail('routed_state_not_rigid_native_conversion',tick)
            continue
        if row.get('reason') == 'locked_on_release':
            pair_ticks = row.get('lock_pose_bracket_ns')
            release = row.get('lock_stamp_ns')
            if not (isinstance(pair_ticks,list) and len(pair_ticks)==2
                    and all(valid_stamp(t) for t in (*pair_ticks,release))):
                fail('missing_release_pose_bracket', tick)
                continue
            lo,hi = pair_ticks
            a,b = admitted_pair(lo,epoch), admitted_pair(hi,epoch)
            if not (lo <= release <= hi <= tick and a and b):
                fail('release_bracket_not_admitted_svin2', tick)
                continue
            w = (release-lo)/(hi-lo) if hi>lo else 0.
            reference = (1-w)*np.asarray(a[0].position)+w*np.asarray(b[0].position)
            if not close_vector(row.get('lock_ne_m'),reference[:2]):
                fail('controller_lock_differs_from_release_bracket', tick)
                continue
        stamps.add(source)

    passed = bool(config_ok and all(graph_checks.values()) and truth_status==0 and samples and not source_errors)
    return dict(passed=passed, router_estimator_only_configuration=config_ok, graph_checks=graph_checks,
                truth_labeled_router_messages=truth_status, active_control_rows=len(samples),
                exact_native_pose_stamps=len(stamps), epochs=len(datum), failures=source_errors)


def interpolate(t, times, truth):
    """Return continuous pose and world velocity without extrapolating."""
    i = bisect_left(times,t)
    if i < len(times) and times[i] == t:
        x = truth[t]
        return np.asarray(x.position), x.rotation.apply(x.velocity)
    if i == 0 or i == len(times) or times[i]-times[i-1] > MAX_TRUTH_GAP_NS:
        raise ValueError(f'missing close truth source bracket at {t}')
    lo,hi = times[i-1],times[i]
    a,b = truth[lo],truth[hi]
    f = (t-lo)/(hi-lo)
    p = (1-f)*np.asarray(a.position)+f*np.asarray(b.position)
    # Interpolate world velocities. Do not interpolate body twists in a body
    # frame that changes across the two simulator samples.
    v = (1-f)*a.rotation.apply(a.velocity)+f*b.rotation.apply(b.velocity)
    return p,v


def physical_metrics(samples, truth_rows, joy_rows):
    truth = index_samples(truth_rows)
    if any(x.frames[0] != 'world_ned' or x.frames[1] not in ('bluerov2/odometry','bluerov2/base_link')
           for x in truth.values()):
        raise ValueError('simulator truth not in the frozen world NED / body FRD frames')
    times = sorted(truth)
    joy = index_samples(joy_rows)
    if any(len(a)!=4 or not np.isfinite(a).all() for a in joy.values()):
        raise ValueError('invalid four-axis Joy record')
    joy_times = sorted(joy)
    active = lambda t: any(abs(axis) > .08 for axis in joy[t])
    edges = [b for a,b in zip(joy_times,joy_times[1:]) if active(a) and not active(b)]
    releases = [r for r in samples if r.get('reason') == 'locked_on_release']
    if len(releases)!=1 or edges!=[releases[0].get('lock_stamp_ns')]:
        return dict(available=False, complete_hold_window=False, joy_release_matches_lock=False,
                    bag_joy_release_count=len(edges), controller_lock_count=len(releases))
    release = releases[0]
    t0, latch = edges[0], release['source_ns']
    brake = next((r['source_ns'] for r in samples if r.get('mode')=='brake'
                  and r.get('reason')=='awaiting_release_pose' and r.get('joy_stamp_ns')==t0
                  and t0<=r['source_ns']<latch),latch)
    if not t0 <= brake:
        raise ValueError('controller braking predates the Joy release')
    p0,v0 = interpolate(t0,times,truth)

    def distance(t):
        return float(np.linalg.norm(interpolate(t,times,truth)[0][:2] - p0[:2]))

    def window(a,b):
        lo,hi = bisect_left(times,a),bisect_left(times,b)
        samples = [a,*times[lo:hi],b]
        if any(v-u>MAX_TRUTH_GAP_NS for u,v in zip(samples,samples[1:])):
            raise ValueError(f'gap in simulator truth between {a} and {b}')
        return max(distance(t) for t in samples)

    returning = next((r['source_ns'] for r in samples if r.get('mode')=='return' and r['source_ns']>brake),None)
    hold_rows = []
    for r in samples:
        if returning is None or r['source_ns'] <= returning:
            continue
        if r.get('mode')=='hold' and r.get('translation_permitted') is True and r.get('lock_stamp_ns')==t0:
            if hold_rows and r['source_ns']-hold_rows[-1] > MAX_FEEDBACK_AGE_NS:
                break
            hold_rows.append(r['source_ns'])
        elif hold_rows:
            break

    holding = hold_rows[0] if hold_rows else None
    cutoff = holding+10*NS if holding is not None else None
    complete = bool(hold_rows and hold_rows[-1]>=cutoff)
    final = distance(cutoff) if complete else None
    return dict(
        available=True, joy_release_matches_lock=True, complete_hold_window=complete,
        reference='independent simulator position at the bag Joy release source stamp, world NED, no trajectory fit',
        actual_sample_frames='world_ned position and body FRD velocity rotated into world',
        joy_release_source_ns=t0, brake_source_ns=brake, lock_latch_source_ns=latch,
        return_source_ns=returning,
        hold_source_ns=holding, first_hold_end_source_ns=cutoff if complete else None,
        actual_xy_at_release_m=p0[:2].tolist(),
        actual_horizontal_speed_at_release_mps=float(np.linalg.norm(v0[:2])),
        max_horizontal_overshoot_before_return_m=window(t0,returning) if returning is not None else None,
        horizontal_error_at_first_return_m=distance(returning) if returning is not None else None,
        actual_hold_duration_s=(hold_rows[-1]-holding)/NS if hold_rows else 0.,
        max_hold_horizontal_error_m=window(holding,cutoff) if complete else None,
        final_hold_horizontal_error_m=final,
        final_10_s_horizontal_error_below_0p10_m=bool(final is not None and final<.10),
        truth_source_samples=len(times), truth_max_gap_ns=MAX_TRUTH_GAP_NS,
    )


def audit(run_dir):
    run_dir = Path(run_dir)
    pilot = read_jsonl(run_dir / 'pilot.jsonl')
    samples = [r for r in pilot if r.get('event') == 'hold_sample']
    streams = bag_streams(run_dir / 'raw')
    router = read_jsonl(run_dir / 'feedback.jsonl')
    graph_file = run_dir / 'graph.json'
    graph = json.loads(graph_file.read_text()) if graph_file.is_file() else {}
    source = prove_controller_source(samples,streams,router,graph)
    physical = physical_metrics(samples,streams[TRUTH],streams[JOY_TOPIC])
    finished = [r for r in pilot if r.get('event') in ('task_finished','run_finished')]
    complete = (len(finished)==2 and [r['event'] for r in finished]==['task_finished','run_finished']
                and all(r.get('task_reference_completed') is True and r.get('feedback_source') == 'svin2'
                        for r in finished)
                and not any(r.get('event')=='run_failed' for r in pilot))
    return dict(
        passed=bool(source['passed'] and complete and physical['complete_hold_window']),
        scope='offline audit integrity and complete physical window only, not performance or formal BR/H acceptance',
        case='B0', feedback_source='svin2', truth_use='offline only',
        source_isolation_passed=source['passed'], source_isolation=source,
        task_and_run_completed=complete, physical_truth=physical)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run_dir', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    try:
        result = audit(a.run_dir)
    except (AttributeError, KeyError, OSError, TypeError, ValueError, sqlite3.Error) as error:
        result = dict(passed=False, source_isolation_passed=False, truth_use='offline only', error=str(error))
    content = json.dumps(result,indent=2,allow_nan=False)+'\n'
    if a.out:
        with a.out.open('x') as stream:
            stream.write(content)
    else:
        print(content,end='')
    return int(not result['passed'])


if __name__ == '__main__':
    raise SystemExit(main())
