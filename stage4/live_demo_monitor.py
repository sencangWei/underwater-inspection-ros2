"""Display live ROS data and controller evidence, without publishing or reading truth topics."""

import argparse
from collections import deque
from dataclasses import dataclass, field
import json
from math import asin, atan2, degrees, dist, hypot, isfinite
import os
from pathlib import Path
import tempfile
from time import monotonic_ns


NS = 1_000_000_000
CAMERA_LEFT = '/bluerov2/stereo/left/camera_info'
CAMERA_RIGHT = '/bluerov2/stereo/right/camera_info'
IMU = '/bluerov2/imu'
PRESSURE = '/bluerov2/pressure'
SONAR = '/bluerov2/msis/last_beam'
MAPPING = '/stage3/map/octomap_full'
GRID = '/stage3/map/octomap_grid'
PLAN = '/plan'
FEEDBACK = '/stage2/feedback/status'
CURRENT = '/stage1_sim/current_velocity_applied'
PILOT = '/stage2/pilot/event'


def stamp(value):
    return value.sec * NS + value.nanosec


def finite(value):
    return value if type(value) in (float, int) and isfinite(value) else None


def vec3(msg):
    return [finite(msg.x), finite(msg.y), finite(msg.z)]


def source_value(value):
    return value if type(value) is int and value > 0 else None


def imu_values(message):
    q = [*vec3(message.orientation),finite(message.orientation.w)]
    values = dict(gyro_rad_s=vec3(message.angular_velocity), acceleration_m_s2=vec3(message.linear_acceleration),
                  orientation_xyzw=q,orientation_rpy_deg=None)
    if message.orientation_covariance[0] == -1 or any(v is None for v in q):
        return values
    norm = hypot(*q)
    if not .9 <= norm <= 1.1:
        return values
    x,y,z,w = (v/norm for v in q)
    values['orientation_rpy_deg'] = [degrees(atan2(2*(w*x+y*z),1-2*(x*x+y*y))),
        degrees(asin(max(-1.,min(1.,2*(w*y-z*x))))), degrees(atan2(2*(w*z+x*y),1-2*(y*y+z*z)))]
    return values


@dataclass
class Stream:
    source_ns: int | None = None
    receipt_ns: int | None = None
    values: dict = field(default_factory=dict)
    rates: deque = field(default_factory=lambda: deque(maxlen=256))

    def observe(self, source_ns, receipt_ns, values):
        if source_ns is not None and self.source_ns is not None and source_ns < self.source_ns:
            self.rates.clear()
        if source_ns is None or source_ns != self.source_ns:
            self.rates.append(receipt_ns)
        self.source_ns, self.receipt_ns, self.values = source_ns, receipt_ns, values

    def status(self, now_ns, clock_ns, age_limit):
        if self.receipt_ns is None:
            return {'state': 'no_messages'}
        wall_age = (now_ns - self.receipt_ns)/NS
        source_age = None if self.source_ns is None or clock_ns is None else (clock_ns-self.source_ns)/NS
        times = [t for t in self.rates if now_ns-t<=2*NS]
        rate = (len(times)-1)*NS/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else None
        if wall_age > age_limit or (source_age is not None and source_age > age_limit):
            state = 'stale'
        elif source_age is not None and source_age < 0:
            state = 'ahead_of_last_clock'
        else:
            state = 'receiving'
        return dict(state=state, source_ns=self.source_ns, source_age_ms=None if source_age is None else round(source_age*1000, 2),
                    receipt_age_ms=round(wall_age*1000, 2), unique_receipt_hz=None if rate is None else round(rate, 2),
                    values=self.values)


class DemoClock:
    def __init__(self):
        self.samples = deque(maxlen=512)

    def observe(self, source_ns, now_ns):
        if source_ns is None or (self.samples and source_ns == self.samples[-1][0]):
            return
        if self.samples and source_ns < self.samples[-1][0]:
            self.samples.clear()
        self.samples.append((source_ns, now_ns))

    def status(self, now_ns, age_limit):
        if not self.samples:
            return dict(state='no_messages', sim_s_per_wall_s=None)
        source, wall = self.samples[-1]
        age = now_ns-wall
        stale = age > age_limit*NS
        while len(self.samples) > 1 and now_ns-self.samples[0][1] > 2*NS:
            self.samples.popleft()
        first_source, first_wall = self.samples[0]
        pace = (source-first_source)/(wall-first_wall) if not stale and wall-first_wall >= NS//2 else None
        return dict(state='stale' if stale else 'receiving', source_ns=source, receipt_age_ms=round(age/1e6,2),
                    sim_s_per_wall_s=None if pace is None else round(pace,3))


class JsonTail:
    """Read only new complete lines, including when a runner creates the file later."""
    def __init__(self, path):
        self.path, self.offset, self.identity = path, 0, None

    def read(self):
        if self.path is None:
            return
        try:
            stream = self.path.open('rb')
        except FileNotFoundError:
            return
        with stream:
            meta = os.fstat(stream.fileno())
            identity = (meta.st_dev, meta.st_ino)
            if self.identity != identity or meta.st_size < self.offset:
                self.identity, self.offset = identity, 0
            stream.seek(self.offset)
            for line in stream:
                if not line.endswith(b'\n'):
                    break
                self.offset += len(line)
                try:
                    value = json.loads(line)
                except (ValueError, UnicodeError):
                    continue
                if isinstance(value, dict):
                    yield value


class HoldStatus:
    def __init__(self):
        self.latest = Stream()
        self.key = self.start = self.peak = self.at_10s = self.last_ns = None
        self.trace = deque(maxlen=256)
        self.holding = False

    def reset_window(self):
        self.start = self.peak = self.at_10s = None
        self.trace.clear()

    def status(self, now_ns, clock_ns, age_limit):
        return dict(**self.latest.status(now_ns,clock_ns,age_limit),error_trace=[[t/NS,e] for t,e in self.trace])

    def on_row(self, row, now_ns):
        event = row.get('event')
        src = source_value(row.get('source_ns'))
        if src is None or event not in ('hold_sample','run_failed','task_finished','run_finished'):
            return
        last = self.latest.values
        if event != 'hold_sample':
            self.latest.observe(src, now_ns, {**last, 'event': event, 'reason': row.get('reason', last.get('reason'))})
            return
        feedback = row.get('feedback_source')
        key = (feedback, row.get('feedback_epoch'), source_value(row.get('lock_stamp_ns')))
        if key == self.key and src == self.last_ns:
            return
        if key != self.key or (self.last_ns is not None and not 0 < src-self.last_ns <= NS//4):
            self.key = key
            self.reset_window()
        self.last_ns = src
        pos, lock = row.get('ne_m'), row.get('lock_ne_m')
        valid = lambda p: isinstance(p, (list,tuple)) and len(p)==2 and all(finite(x) is not None for x in p)
        error = finite(dist(pos,lock)) if valid(pos) and valid(lock) and key[-1] is not None else None
        holding = row.get('mode') == 'hold' and row.get('translation_permitted') is True and error is not None
        if holding:
            if not self.holding:
                self.reset_window()
            if self.start is None:
                self.start, self.peak = src, error
            self.peak = max(self.peak,error)
            elapsed_ns = src-self.start
            if not self.trace or elapsed_ns-self.trace[-1][0] >= NS//10:
                self.trace.append([elapsed_ns,error])
            if src-self.start >= 10*NS and self.at_10s is None:
                self.at_10s = {'error_m':error, 'elapsed_s':elapsed_ns/NS}
        elif self.at_10s is None:
            self.reset_window()
        self.holding = holding
        pose_ns = source_value(row.get('pose_stamp_ns'))
        self.latest.observe(src, now_ns, dict(event=event, mode=row.get('mode'), reason=row.get('reason'),
            feedback_source=feedback, lock_source_ns=key[-1], ne_m=pos if valid(pos) else None,
            lock_ne_m=lock if valid(lock) else None, joy_source_ns=source_value(row.get('joy_stamp_ns')),
            pose_source_ns=pose_ns, control_pose_age_ms=(src-pose_ns)/1e6 if pose_ns is not None and src>=pose_ns else None,
            controller_horizontal_lock_offset_m=error,
            error_scope=('truth-feedback control comparison only' if feedback == 'truth' else
                         'controller-estimated lock offset, not independent localization accuracy'),
            hold_elapsed_s=(src-self.start)/NS if holding else None,
            hold_peak_offset_m=self.peak, first_sample_at_or_after_10s=self.at_10s))


class KnownPipeStatus:
    """A separate P01 truth-control trace; never qualifies an online map or Nav2 path."""

    def __init__(self):
        self.latest = Stream()
        self.trace = deque(maxlen=512)

    def on_row(self, row, now_ns):
        plan = row.get('plan_id')
        t = source_value(row.get('source_ns'))
        event = row.get('event')
        if (t is None or row.get('feedback_source') != 'truth' or not isinstance(plan,str) or not plan
                or event not in ('known_pipe_tracking','known_pipe_goal_reached','run_failed')):
            return
        last = self.latest.values
        if last and t < self.latest.source_ns:
            return
        if event == 'known_pipe_tracking':
            actual, target = row.get('actual_ned_m'), row.get('target_ned_m')
            pose_t = source_value(row.get('actual_pose_source_ns'))
            def valid(point):
                return isinstance(point,list) and len(point) == 3 and all(finite(x) is not None for x in point)
            if not valid(actual) or not valid(target) or pose_t is None or not 0 <= t-pose_t <= NS//4:
                return
            if last.get('plan_id') == plan:
                if t == self.latest.source_ns or last['event'] != 'known_pipe_tracking':
                    return
            else:
                self.trace.clear()
            self.trace.append(dict(target_north_depth_m=[target[0],target[2]],
                                   actual_north_depth_m=[actual[0],actual[2]]))
            self.latest.observe(t,now_ns,dict(event=event,plan_id=plan,actual_pose_source_ns=pose_t,
                target_ned_m=target,actual_ned_m=actual,goal_distance_m=finite(row.get('goal_distance_m'))))
        elif last.get('plan_id') == plan:
            self.latest.observe(t,now_ns,{**last,'event':event,'final_error_m':finite(row.get('final_error_m')),
                                         'reason':row.get('reason')})

    def status(self, now_ns, clock_ns, age_limit):
        return dict(scope='P01 known-map tracking, explicit simulator truth control comparison only',
                    **self.latest.status(now_ns,clock_ns,age_limit),north_depth_trace=list(self.trace))


def query_status(row):
    if row.get('published_commands') is not False:
        return None
    if row.get('kind') == 'live_map_query_rejected' and isinstance(row.get('reason'),str):
        return dict(result='REJECTED', reason=row['reason'], start_source='exact_admitted_svin2',
                    execution='read_only_query_never_commands')
    if row.get('kind') != 'live_map_query' or not isinstance(row.get('three_d'), dict):
        return None
    raw = row['three_d'].get('result')
    if raw not in ('planned','PATH','STOP'):
        return None
    points = row.get('path_local_ned_m')
    if raw == 'planned' and not (row['three_d'].get('all_segments_certified') is True
                                 and isinstance(points,list) and len(points) >= 2):
        return None
    result = 'PATH' if raw == 'planned' else raw
    fixed = row.get('fixed_depth', {})
    certified_plot = (result == 'PATH' and row['three_d'].get('all_segments_certified') is True
                      and isinstance(points,list) and 2 <= len(points) <= 256
                      and all(isinstance(p,list) and len(p)==3 and all(finite(v) is not None for v in p)
                              for p in points))
    start_source = ('exact_admitted_svin2' if row.get('query_start_source') == 'exact_admitted_svin2' else
                    'fixed' if row.get('frozen_local_ned_endpoints') is not None else None)
    return dict(result=result, start_source=start_source, waypoint_count=len(points) if isinstance(points,list) else None,
                fixed_depth_result=fixed.get('result') if isinstance(fixed,dict) else None,
                certified_path_north_depth_m=[[p[0],p[2]] for p in points] if certified_plot else None,
                execution='read_only_query_never_commands')


def grid_projection(data, width, height, resolution, frame_id, limit=96):
    """Bound display size without promoting unknown/partial blocks to free."""
    res = finite(resolution)
    if not (width > 0 and height > 0 and limit > 0 and res is not None and res > 0
            and width*height <= 1024*1024 and len(data) == width*height):
        return dict(valid=False,reason='invalid_or_oversized_grid')
    stride = (max(width,height)+limit-1)//limit
    cells = []
    for top in range(0,height,stride):
        for left in range(0,width,stride):
            right = min(left+stride,width)
            bottom = min(top+stride,height)
            color = 0
            for y in range(top,bottom):
                start = y*width
                row = data[start+left:start+right]
                if any(50 <= v <= 100 for v in row):
                    color = 100
                    break
                if any(v != 0 for v in row):
                    color = -1
            cells.append(color)
    return dict(valid=True,frame_id=frame_id,raw_width=width,raw_height=height,resolution_m=res,
                width=(width+stride-1)//stride,height=(height+stride-1)//stride,stride=stride,cells=cells,
                scope='native OctoMap 2D top-view projection, display only; not the 3D planning map')


def atomic_write(path, payload):
    name = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix=f'.{path.name}.', delete=False) as f:
            name = f.name
            f.write(payload+'\n')
        os.replace(name,path)
    finally:
        if name is not None:
            Path(name).unlink(missing_ok=True)


def terminal_line(data):
    state_labels = {'no_messages':'待数据','stale':'过期','ahead_of_last_clock':'超前待对齐','receiving':'在线'}

    def brief(stream, field=None):
        state = state_labels.get(stream['state'],stream['state'])
        values = stream.get('values',{})
        hz = stream.get('unique_receipt_hz')
        value = values.get(field) if field else None
        rendered = f'{value:.3f}' if isinstance(value,float) else str(value)
        return '/'.join([state]+([f'{hz:g}Hz'] if hz is not None else [])+([rendered] if value is not None else []))

    streams = data['streams']
    feedback = streams['feedback'].get('values',{})
    fields = ('left_camera','right_camera','imu','bar30','ping360')
    return ('传感器 ' + ' | '.join(f'{label} {brief(streams[k],field)}' for label,k,field in zip(
        ('左目','右目','IMU','深度(m)','声呐'),fields,('height','height',None,'depth_m',None)))
        + f' | 地图 {brief(streams["octomap"],"bytes")} | 俯视投影 {brief(streams.get("occupancy_grid",{"state":"no_messages"}))}'
        + f' | Nav2 {brief(streams["nav2_path"],"observation")}'
        + f' | 三维查询 {brief(data["three_d_query"],"result")} | 在线规划跟踪未核验'
        + f' | 已知地图真值跟踪 {brief(data.get("known_pipe_tracking",{"state":"no_messages"}),"event")}'
        + f' | 海流NED {brief(streams.get("current",{"state":"no_messages"}),"applied_ned_m_s")}'
        + f' | 锁点 {brief(data["hold"],"mode")} | 控制反馈偏移(m) {brief(data["hold"],"controller_horizontal_lock_offset_m")}'
        + f' | 反馈 {feedback.get("reason") or "待数据"}')


def run(args):
    import rclpy
    from geometry_msgs.msg import Vector3
    from nav_msgs.msg import OccupancyGrid, Path as NavPath
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, FluidPressure, Imu, LaserScan
    from std_msgs.msg import String

    rclpy.init(args=[])
    node = Node('stage4_live_demo_monitor')
    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    names = dict(left_camera=CAMERA_LEFT,right_camera=CAMERA_RIGHT,imu=IMU,bar30=PRESSURE,
                 ping360=SONAR,feedback=FEEDBACK,current=CURRENT,octomap=MAPPING,occupancy_grid=GRID,nav2_path=PLAN)
    streams = {key:Stream() for key in names}
    pilot, query = JsonTail(args.pilot_log), JsonTail(args.query_log)
    hold, result, pipe = HoldStatus(), Stream(), KnownPipeStatus()
    clock_ns = None
    demo_clock = DemoClock()

    def on_clock(msg):
        nonlocal clock_ns, hold, result, pipe
        sample = source_value(stamp(msg.clock))
        if sample is not None and clock_ns is not None and sample < clock_ns:
            streams.update({key:Stream() for key in names})
            hold, result, pipe = HoldStatus(), Stream(), KnownPipeStatus()
        clock_ns = sample
        demo_clock.observe(sample,monotonic_ns())

    def bind(key, kind, values):
        def on_message(msg):
            header = getattr(msg,'header',None)
            streams[key].observe(source_value(stamp(header.stamp)) if header is not None else None,
                                 monotonic_ns(),values(msg))
        node.create_subscription(kind,names[key],on_message,qos)

    def on_feedback(msg):
        try:
            row = json.loads(msg.data)
            fields = {k:row.get(k) for k in ('feedback_source','truth_comparison','horizontal_valid','time_status',
                                           'reason','odometry_published')}
        except (ValueError, AttributeError):
            return
        fields['pose_source_ns'] = source_value(row.get('source_ns'))
        streams['feedback'].observe(source_value(row.get('output_ns')),monotonic_ns(),fields)

    def on_pilot(msg):
        try:
            row = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(row,dict):
            now = monotonic_ns()
            if row.get('plan_id'):
                pipe.on_row(row,now)
            else:
                hold.on_row(row,now)

    map_note = None
    try:
        from octomap_msgs.msg import Octomap
    except ImportError:
        map_note = 'octomap_msgs unavailable in sourced ROS environment'
    else:
        bind('octomap',Octomap,lambda m:dict(frame_id=m.header.frame_id,resolution_m=finite(m.resolution),
                                           bytes=len(m.data),binary=m.binary))
    node.create_subscription(Clock,'/clock',on_clock,qos)
    for key in ('left_camera','right_camera'):
        bind(key,CameraInfo,lambda m:dict(width=m.width,height=m.height,rate_scope='CameraInfo metadata, not decoded RGB'))
    bind('imu',Imu,imu_values)
    bind('bar30',FluidPressure,lambda m:dict(gauge_pa=finite(m.fluid_pressure),
        depth_m=finite(m.fluid_pressure/(args.water_density*9.81)),water_density_kg_m3=args.water_density))
    bind('ping360',LaserScan,lambda m:dict(angle_rad=finite(m.angle_min),bin_count=len(m.intensities) or len(m.ranges),
                                         max_range_m=finite(m.range_max),scope='single beam, not full sweep'))
    bind('current',Vector3,lambda m:dict(applied_ned_m_s=vec3(m),scope='unstamped update; static field may be silent'))
    bind('occupancy_grid',OccupancyGrid,lambda m:grid_projection(
        m.data,m.info.width,m.info.height,m.info.resolution,m.header.frame_id))
    bind('nav2_path',NavPath,lambda m:dict(poses=len(m.poses),
        observation='path_published' if m.poses else 'empty_path_not_proof_of_stop',execution='not_verified'))
    node.create_subscription(String,FEEDBACK,on_feedback,qos)
    if args.pilot_log is None:
        node.create_subscription(String,PILOT,on_pilot,qos)

    def emit():
        now = monotonic_ns()
        for row in pilot.read():
            if row.get('plan_id'):
                pipe.on_row(row,now)
            else:
                hold.on_row(row,now)
        for row in query.read():
            decision = query_status(row)
            if decision is not None:
                # Receipt time alone cannot certify a query on an old map.
                result.observe(source_value(row.get('source_stamp_ns')),now,decision)
        data = dict(scope='read-only status; no truth topic or actuation subscription', clock_ns=clock_ns,
                    clock=demo_clock.status(now,args.stale_after),
                    clock_state='no_messages' if clock_ns is None else 'seen', map_support=map_note,
                    streams={k:dict(topic=names[k], **v.status(now,clock_ns,args.stale_after)) for k,v in streams.items()},
                    three_d_query=result.status(now,clock_ns,args.stale_after),
                    known_pipe_tracking=pipe.status(now,clock_ns,args.stale_after),
                    hold=dict(input=str(args.pilot_log) if args.pilot_log else PILOT,
                              **hold.status(now,clock_ns,args.stale_after)),
                    trajectory_execution='not_verified_by_monitor')
        payload = json.dumps(data,allow_nan=False,separators=(',',':'))
        if args.json_out is not None:
            atomic_write(args.json_out,payload)
        if not args.quiet:
            print(terminal_line(data) if args.format == 'hud' else payload,flush=True)

    interval_ns = int(NS/args.rate)
    end = monotonic_ns()+int(args.duration*NS) if args.duration is not None else None
    upcoming = monotonic_ns()
    try:
        while rclpy.ok() and (end is None or monotonic_ns()<end):
            rclpy.spin_once(node,timeout_sec=.05)
            now = monotonic_ns()
            if now >= upcoming:
                emit()
                upcoming = now+interval_ns
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json-out',type=Path,help='atomically update a new JSON status file')
    parser.add_argument('--pilot-log',type=Path,help='current run pilot.jsonl, never a rosbag')
    parser.add_argument('--query-log',type=Path,help='current run live_3d_queries.jsonl')
    parser.add_argument('--rate',type=float,default=2.,help='monitor output Hz')
    parser.add_argument('--stale-after',type=float,default=2.,help='display freshness only, seconds')
    parser.add_argument('--water-density',type=float,default=1031.,help='match condition.yaml, kg/m³')
    parser.add_argument('--duration',type=float,help='stop monitoring after this many wall seconds')
    parser.add_argument('--format',choices=('json','hud'),default='json',help='terminal output format')
    parser.add_argument('--quiet',action='store_true',help='write only the JSON status file')
    args = parser.parse_args()
    if (not all(isfinite(x) and x>0 for x in (args.rate,args.stale_after,args.water_density)) or args.rate>10
            or (args.duration is not None and (not isfinite(args.duration) or args.duration<=0))):
        parser.error('expected positive display settings and a rate no greater than 10 Hz')
    if args.quiet and args.json_out is None:
        parser.error('--quiet requires --json-out')
    if args.json_out is not None and (args.json_out.exists() or args.json_out.is_symlink()):
        parser.error('choose a new --json-out path for this monitor')
    run(args)


if __name__ == '__main__':
    main()
