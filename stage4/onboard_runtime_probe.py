"""Measure a live ROS graph using only telemetry subscriptions."""

import argparse
from collections import Counter, OrderedDict, deque
import json
from math import isfinite
from pathlib import Path
from platform import machine
from time import monotonic_ns

from live_demo_monitor import NS, atomic_write, source_value, stamp
from online_bay_tracking import LEASE_AGE_NS, LEASE_TOPIC, MAP_TOPIC, native_identity
from online_plan_handoff import LOCAL_FRAMES, MAX_POSE_AGE_NS

POSE = '/stage2/feedback/odometry'
STATUS = '/stage2/feedback/status'
PILOT = '/stage2/pilot/event'
DEPTH = '/stage2/feedback/depth'
WRENCH = '/bluerov2/thruster_manager/input_stamped'
NATIVE = '/stage2_vio/okvis_odometry'
CLOCK = '/clock'
SENSOR_TOPICS = (
    '/bluerov2/stereo/left/image_color', '/bluerov2/stereo/right/image_color',
    '/bluerov2/imu', '/bluerov2/pressure', '/bluerov2/msis/last_beam',
    '/bluerov2/optical_acoustic_fls/image',
)
WINDOW = 4096


def remember(table, key, value):
    table[key] = value
    table.move_to_end(key)
    if len(table) > WINDOW:
        table.popitem(last=False)


def summaries(samples):
    if not samples:
        return {'samples': 0}
    data = sorted(samples)
    index = (len(data)-1) * .95
    lo = int(index)
    hi = min(lo+1, len(data)-1)
    return dict(samples=len(data), min=data[0]/1e6,
                p95=(data[lo]+(data[hi]-data[lo])*(index-lo))/1e6, max=data[-1]/1e6)


class Timing:
    def __init__(self):
        self.count = 0
        self.first = self.last = None
        self.source = None
        self.ages = deque(maxlen=WINDOW)
        self.gaps = deque(maxlen=WINDOW)
        self.future = 0

    def observe(self, source, wall, clock):
        self.count += 1
        if self.first is None:
            self.first = wall
        if self.last is not None:
            self.gaps.append(wall-self.last)
        self.last, self.source = wall, source
        if source is not None and clock is not None:
            age = clock-source
            self.ages.append(age)
            self.future += int(age < 0)

    def report(self, duration):
        span = self.last-self.first if self.first is not None else 0
        return dict(messages=self.count, source_ns=self.source, first_receipt_monotonic_ns=self.first,
                    last_receipt_monotonic_ns=self.last, rate_over_run_hz=self.count*NS/duration,
                    first_to_last_hz=(self.count-1)*NS/span if span > 0 else None,
                    future_at_receipt=self.future, source_age_ms=summaries(self.ages),
                    receipt_gap_ms=summaries(self.gaps))


class Probe:
    def __init__(self, source_clock):
        self.source_clock = source_clock
        self.streams = {topic: Timing() for topic in
                        (POSE,STATUS,PILOT,DEPTH,WRENCH,NATIVE,MAP_TOPIC,LEASE_TOPIC,'map_content','exact_pose')}
        self.counts = Counter()
        self.stop_reasons = Counter()
        self.latest_pilot_events = {}
        self.poses, self.statuses, self.pairs = OrderedDict(), OrderedDict(), OrderedDict()
        self.maps, self.map_content = OrderedDict(), OrderedDict()
        self.clock_first = self.clock_last = None
        self.pose_pair_skew = deque(maxlen=WINDOW)
        self.guidance_ages = {key: deque(maxlen=WINDOW) for key in ('pose','map','remaining_lease')}

    def clock(self, source, wall):
        tick = source_value(source)
        if tick is None:
            return
        if self.clock_last is None or tick < self.clock_last[0]:
            if self.clock_last is not None:
                self.counts['clock_regressions'] += 1
                for cache in (self.poses,self.statuses,self.pairs,self.maps,self.map_content):
                    cache.clear()
            self.clock_first = (tick,wall)
        if self.clock_last is None or tick != self.clock_last[0]:
            self.clock_last = (tick,wall)

    def use_clock(self, wall, ros_wall=None):
        if self.source_clock == 'ros-wall':
            return source_value(ros_wall)
        if (self.source_clock == 'sim' and self.clock_last is not None
                and 0 <= wall-self.clock_last[1] <= MAX_POSE_AGE_NS):
            return self.clock_last[0]
        return None

    def _pair(self, source, wall, clock):
        if source not in self.poses or source not in self.statuses:
            return
        received, epoch = self.statuses.pop(source)
        pose_wall = self.poses.pop(source)
        identity = epoch,source
        if identity in self.pairs:
            return
        remember(self.pairs, identity, True)
        self.pose_pair_skew.append(abs(received-pose_wall))
        self.streams['exact_pose'].observe(source,wall,clock)
        if clock is not None and 0 <= clock-source <= MAX_POSE_AGE_NS:
            self.counts['exact_pose_fresh_at_probe'] += 1

    def odom(self, source, frames, wall, clock):
        self.streams[POSE].observe(source,wall,clock)
        if source is None or frames != LOCAL_FRAMES:
            self.counts['malformed_pose'] += 1
            return
        if source not in self.poses:
            remember(self.poses,source,wall)
        self._pair(source,wall,clock)

    def status(self, row, wall, clock):
        source = source_value(row.get('source_ns'))
        self.streams[STATUS].observe(source_value(row.get('output_ns')),wall,clock)
        epoch = row.get('clock_map_id')
        if (source is None or not isinstance(epoch,str) or not epoch
                or row.get('sample_time_session_ns') != source
                or (row.get('frame_id'),row.get('child_frame_id')) != LOCAL_FRAMES
                or row.get('feedback_source') != 'svin2' or row.get('truth_comparison') is not False
                or row.get('horizontal_valid') is not True or row.get('full_state_valid') is not True
                or row.get('time_status') != 'valid' or row.get('odometry_published') is not True
                or row.get('reason') != 'selected_source_admitted'):
            self.counts['non_admitted_status'] += 1
            return
        if source not in self.statuses:
            remember(self.statuses,source,(wall,epoch))
        self._pair(source,wall,clock)

    def map(self, msg, wall, clock):
        source = source_value(stamp(msg.header.stamp))
        self.streams[MAP_TOPIC].observe(source,wall,clock)
        identity = native_identity(msg)
        if source is None or identity is None:
            self.counts['unusable_octomap'] += 1
            return
        _, digest, resolution = identity
        remember(self.maps,(source,digest),True)
        revision = resolution,digest
        if revision not in self.map_content:
            self.streams['map_content'].observe(source,wall,clock)
        else:
            self.counts['duplicate_map_content'] += 1
        remember(self.map_content,revision,True)

    def guidance(self, row, wall, clock):
        issued,pose,map_ns = (source_value(row.get(k)) for k in ('issued_ns','pose_source_ns','map_source_ns'))
        self.streams[LEASE_TOPIC].observe(issued,wall,clock)
        digest,epoch = row.get('native_payload_sha256'),row.get('clock_map_id')
        if (None in (issued,pose,map_ns) or not isinstance(epoch,str) or not epoch
                or not isinstance(digest,str) or len(digest) != 64 or not map_ns <= pose <= issued):
            self.counts['malformed_guidance'] += 1
            return
        self.counts['guidance_time_order_valid'] += 1
        self.guidance_ages['pose'].append(issued-pose)
        self.guidance_ages['map'].append(issued-map_ns)
        if (epoch,pose) in self.pairs and (map_ns,digest) in self.maps:
            self.counts['guidance_matched_at_probe'] += 1
        if clock is not None:
            self.guidance_ages['remaining_lease'].append(issued+LEASE_AGE_NS-clock)
            if clock-issued > LEASE_AGE_NS:
                self.counts['guidance_expired_at_probe'] += 1

    def pilot(self, row, wall, clock):
        source = source_value(row.get('source_ns'))
        self.streams[PILOT].observe(source,wall,clock)
        event = row.get('event')
        if event in ('live_bay_tracking_started','live_bay_tracking_sample','live_bay_tracking_stop',
                     'live_bay_goal_reached','tracking_loss','tracking_resumed','run_failed','task_finished'):
            self.counts[event] += 1
            self.latest_pilot_events[event] = dict(source_ns=source,receipt_monotonic_ns=wall)
        if event in ('live_bay_tracking_stop','run_failed'):
            reason = str(row.get('reason','unreported'))[:100]
            self.stop_reasons[reason if len(self.stop_reasons)<32 or reason in self.stop_reasons else 'other'] += 1

    def report(self, duration):
        pace = None
        if self.clock_first is not None and self.clock_last is not None:
            start_source,start_wall = self.clock_first
            end_source,end_wall = self.clock_last
            if end_wall > start_wall:
                pace = (end_source-start_source)/(end_wall-start_wall)
        return dict(duration_s=duration/NS, configured_source_clock=self.source_clock,
                    sim_source_seconds_per_wall_second=pace, counts=dict(self.counts),
                    latest_pilot_events=self.latest_pilot_events,
                    stop_reasons=dict(self.stop_reasons), streams={k:s.report(duration) for k,s in self.streams.items()},
                    pose_status_receipt_skew_ms=summaries(self.pose_pair_skew),
                    guidance_source_timing_ms={k:summaries(v) for k,v in self.guidance_ages.items()},
                    measurement_scope='passive observer; guidance receipt alone does not prove actuator use',
                    bounded_recency_records=WINDOW)


def host():
    model = None
    for path in ('/sys/firmware/devicetree/base/model','/proc/device-tree/model'):
        try:
            model = Path(path).read_bytes().rstrip(b'\x00').decode(errors='replace')
            break
        except OSError:
            continue
    return dict(architecture=machine(), device_model=model)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--source-clock', choices=('unverified','sim','ros-wall'), default='unverified',
                        help='use ros-wall only when source headers have verified host-compatible ROS time')
    args, ros_args = parser.parse_known_args()
    if not isfinite(args.seconds) or args.seconds <= 0 or args.output.exists():
        parser.error('provide a positive duration and a new output path')
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from octomap_msgs.msg import Octomap
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import FluidPressure
    from std_msgs.msg import String

    rclpy.init(args=ros_args)
    node = rclpy.create_node('stage4_onboard_runtime_probe')
    if args.source_clock == 'ros-wall' and node.get_parameter('use_sim_time').value:
        node.destroy_node()
        rclpy.try_shutdown()
        parser.error('ros-wall cannot be used with use_sim_time')
    probe, graph = Probe(args.source_clock), {}

    def bind(kind, topic, handler):
        def on_message(msg):
            wall = monotonic_ns()
            clock = probe.use_clock(wall,node.get_clock().now().nanoseconds if args.source_clock == 'ros-wall' else None)
            handler(msg,wall,clock)
        node.create_subscription(kind,topic,on_message,qos_profile_sensor_data)

    def text(handler):
        def use(msg,wall,clock):
            try:
                row = json.loads(msg.data)
            except ValueError:
                row = None
            if isinstance(row,dict):
                handler(row,wall,clock)
            else:
                probe.counts['malformed_json'] += 1
        return use

    def graph_snapshot():
        topics = (CLOCK,*SENSOR_TOPICS,*(k for k in probe.streams if k.startswith('/')))
        for topic in topics:
            found = node.get_publishers_info_by_topic(topic)
            seen = graph.setdefault(topic,dict(max_publishers=0,latest_publishers=[]))
            seen['max_publishers'] = max(seen['max_publishers'],len(found))
            seen['latest_publishers'] = sorted({f'{info.node_namespace}/{info.node_name}'.replace('//','/')
                                                 for info in found})

    bind(Clock,CLOCK,lambda m,w,_:probe.clock(stamp(m.clock),w))
    bind(Odometry,POSE,lambda m,w,c:probe.odom(source_value(stamp(m.header.stamp)),
                                             (m.header.frame_id,m.child_frame_id),w,c))
    bind(Octomap,MAP_TOPIC,probe.map)
    for kind,topic in ((Odometry,NATIVE),(FluidPressure,DEPTH),(WrenchStamped,WRENCH)):
        bind(kind,topic,lambda m,w,c,topic=topic:probe.streams[topic].observe(source_value(stamp(m.header.stamp)),w,c))
    for topic,handler in ((STATUS,probe.status),(LEASE_TOPIC,probe.guidance),(PILOT,probe.pilot)):
        bind(String,topic,text(handler))
    node.create_timer(1.,graph_snapshot,clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
    started = monotonic_ns()
    try:
        while rclpy.ok() and monotonic_ns()-started < args.seconds*NS:
            rclpy.spin_once(node,timeout_sec=.1)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            graph_snapshot()
        result = probe.report(max(1,monotonic_ns()-started))
        atomic_write(args.output,json.dumps(dict(result,host=host(),graph=graph),indent=2,allow_nan=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
