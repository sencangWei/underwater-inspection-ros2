"""Short-lived, simulation-only setpoints from the current native map."""

import hashlib
import json
import math
import time
from collections import deque

import numpy as np

from online_plan_handoff import MAX_POSE_AGE_NS, LivePose, MapKey, live_input_rejection, selected_demo_feedback


LEASE_TOPIC = '/stage4/live_bay/guidance'
MAP_TOPIC = '/stage3/map/octomap_full'
TF_TOPIC = '/stage3/live_tf'
LEASE_AGE_NS = 120_000_000
LOOK_AHEAD_M = .16
GOAL_TOLERANCE_M = .10
SETTLED_SPEED_MPS = .05
KNOWN_ADVICE_AGE_NS = 500_000_000
TERMINAL_ENTRY_M = .18
TERMINAL_EXIT_M = .26
# Existing BlueROV2 cascade gains use the measured 70/62 kg planar masses.
# The allocator keeps its original 55 N axis limit and actuator limits.
B1_FORCE_LIMIT_N = 45.
B1_INTEGRAL_LIMIT_N = 37.
B1_BRAKE_MAX_SPEED_MPS = .16
B1_NAV_SPEED_MPS = .045
B1_STATION_POSITION_GAIN = .55
B1_ROUTE_HOLD_MAX_NS = 8_000_000_000
B1_HOLD_FOUNDATION_MAX_NS = 750_000_000


def _clip_norm(value, limit):
    return value * min(1., limit / max(1e-12, np.linalg.norm(value)))


class CurrentTracking:
    """Bounded inertial-frame velocity PI without simulated current input."""

    def __init__(self,trim_body_n=None):
        self.integral = np.zeros(2)
        self.desired = np.zeros(2)
        self.history = deque(maxlen=12)
        self.epoch = None
        self.pending_trim = None
        if trim_body_n is not None:
            # A seeded offset is a plant prior for one explicit B1 lane, not a
            # higher actuator cap or the physical disturbance read online.
            trim=tuple(trim_body_n)
            if (len(trim)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in trim)
                    or math.hypot(*trim)>B1_INTEGRAL_LIMIT_N):
                raise ValueError('B1 initial body trim must be finite and within the integral force bound')
            self.pending_trim=trim

    def valid_velocity(self, epoch, stamp, position, velocity_ne):
        """Reject persistent direction disagreement with source-stamped positions."""
        if epoch!=self.epoch:
            if self.epoch is not None:
                self.pending_trim=None
            self.history.clear()
            self.integral.fill(0.)
            self.desired.fill(0.)
            self.epoch=epoch
        if self.history and stamp<self.history[-1][0]:
            return False
        while self.history and stamp-self.history[0][0]>600_000_000:
            self.history.popleft()
        if not self.history or stamp>self.history[-1][0]:
            self.history.append((stamp,np.asarray(position,dtype=float).copy()))
        first,origin=self.history[0]
        span=(stamp-first)/1e9
        if span < .25:
            return True
        by_position=(np.asarray(position)-origin)/span
        a,b=np.linalg.norm(by_position),np.linalg.norm(velocity_ne)
        return not (a>.035 and b>.035 and np.dot(by_position,velocity_ne)<-.30*a*b)

    def initialize_trim(self,anchor_yaw):
        """Consume the one-time prior only after a certified actuation decision."""
        if self.pending_trim is None or self.epoch is None:
            return None
        from rolling_motion import world_xy

        trim=self.pending_trim
        self.integral=world_xy(anchor_yaw,trim)
        self.pending_trim=None
        return trim

    def pause(self):
        # A short lease interruption zeros thrust, not the successfully learned
        # bias. No integration occurs until feedback and clearance return.
        self.desired.fill(0.)

    def wrench(self, yaw, velocity_ne, desired_ne, dt, *, station=False):
        from rolling_motion import world_xy

        wanted = _clip_norm(np.asarray(desired_ne), B1_NAV_SPEED_MPS)
        if station:
            self.desired = wanted  # exact velocity cap certified by the station sweep
        else:
            self.desired += _clip_norm(wanted-self.desired, .15*dt)
        error = self.desired-np.asarray(velocity_ne)
        p_force = world_xy(yaw,np.asarray((140.,124.))*world_xy(-yaw,error))
        i_rate = world_xy(yaw,np.asarray((70.,62.))*world_xy(-yaw,error))
        integral = _clip_norm(self.integral+i_rate*dt, B1_INTEGRAL_LIMIT_N)
        total = p_force+integral
        clipped = _clip_norm(total,B1_FORCE_LIMIT_N)
        self.integral = _clip_norm(integral+(clipped-total)*min(1.,.8*dt),B1_INTEGRAL_LIMIT_N)
        return world_xy(-yaw,clipped)


def station_clearance(fixture, pose, velocity, goal):
    """Certify the specific local station recovery and its drift corridor."""
    from rolling_motion import MAX_TILT_RAD, MAX_YAW_RATE_RAD_S

    if (max(abs(pose[3]),abs(pose[4]))>MAX_TILT_RAD
            or abs(velocity[5])>MAX_YAW_RATE_RAD_S
            or np.linalg.norm(velocity[:2])>B1_BRAKE_MAX_SPEED_MPS):
        return 'motion_outside_envelope'
    delta=np.asarray(goal[:2])-pose[:2]
    distance=np.linalg.norm(delta)
    direction=delta/distance if distance>1e-9 else np.zeros(2)
    # A station command tapers to zero as it converges. Certify that bound
    # as well as the full independently measured drift corridor, not an
    # unrelated 0.06 m/s forward cruise past the hold point.
    command_speed=min(B1_NAV_SPEED_MPS,B1_STATION_POSITION_GAIN*distance)
    result=fixture.motion_result(pose[:3],pose[3:6],velocity,direction,distance,
                                 command_speed_mps=command_speed)
    return None if result.allowed else result.reason


def native_identity(msg):
    stamp = msg.header.stamp
    if (msg.id != 'ColorOcTree' or msg.binary or msg.header.frame_id != 'stage3_map' or not len(msg.data)
            or not math.isfinite(msg.resolution) or msg.resolution<=0.):
        return None
    return (stamp.sec*1_000_000_000+stamp.nanosec,
            hashlib.sha256(msg.data.tobytes()).hexdigest(),msg.resolution)


def certificate_hash(rotation, translation):
    return hashlib.sha256(np.r_[rotation.as_matrix().ravel(),translation].astype('>f8').tobytes()).hexdigest()


def follow_target(current, path, edge_free, *, preview_turn=False):
    """Revalidate the remaining route and cap progress toward its next waypoint."""
    if len(path)<2 or not all(math.isfinite(v) for p in path for v in p):
        return None
    # Do not jump to a later leg just because a long chord is locally clear.
    segments = list(zip(path,path[1:]))
    def distance_to_leg(leg):
        a,b=map(np.asarray,leg)
        delta=b-a
        alpha=float(np.dot(np.asarray(current)-a,delta)/max(1e-12,np.dot(delta,delta)))
        return math.dist(current,a+min(1.,max(0.,alpha))*delta)
    idx = min(range(len(segments)),key=lambda i: (distance_to_leg(segments[i]),i))
    if distance_to_leg(segments[idx])>.20:
        return None
    for i,point in enumerate(path[idx+1:],idx+1):
        gap = math.dist(current,point)
        if gap<.035 and point!=path[-1]:
            continue
        if not edge_free(current,point) or not all(edge_free(a,b) for a,b in zip(path[i:],path[i+1:])):
            return None
        # A voxel center is not a station. Preview at most the adjacent leg,
        # within the original lookahead, and certify the shortcut and rejoin.
        if preview_turn and gap < LOOK_AHEAD_M and i+1 < len(path):
            end = path[i+1]
            length = math.dist(point,end)
            if length > 1e-9:
                step = min(1., (LOOK_AHEAD_M-gap)/length)
                candidate = tuple(a+step*(b-a) for a,b in zip(point,end))
                if edge_free(current,candidate) and edge_free(candidate,end):
                    return candidate
        fraction = min(1.,LOOK_AHEAD_M/gap) if gap else 1.
        target = tuple(a+fraction*(b-a) for a,b in zip(current,point))
        return target if edge_free(current,target) else None
    return None


def permitted_target(lease, now, pose, native, tf_digest, max_map_age):
    """No exact source state or newest map/TF identity means no motion."""
    return target_decision(lease,now,pose,native,tf_digest,max_map_age)[0]


def target_decision(lease, now, pose, native, tf_digest, max_map_age):
    """Return guidance and the first failed binding, keeping the original gates."""
    if not isinstance(lease,dict) or pose is None or native is None or tf_digest is None:
        return None,'missing_input'
    issued=lease.get('issued_ns')
    if type(issued) is not int or not 0<=now-issued<=LEASE_AGE_NS:
        return None,'lease_time'
    if (lease.get('map_source_ns')!=native[0] or lease.get('native_payload_sha256')!=native[1]
            or lease.get('native_resolution_m')!=native[2]):
        return None,'native_map'
    if lease.get('tf_sha256')!=tf_digest:
        return None,'transform'
    if lease.get('pose_source_ns')!=pose.source_ns or lease.get('pose_ned_m')!=list(pose.position_ned_m):
        return None,'pose_pair'
    key=MapKey(native[0],'stage3_map',lease.get('clock_map_id'),native[1]+':'+tf_digest)
    reason=live_input_rejection(now,key,pose,max_map_age)
    if reason is not None:
        return None,reason
    values=[]
    for name in ('target_ned_m','goal_ned_m'):
        v=lease.get(name)
        if (not isinstance(v,list) or len(v)!=3
                or any(type(x) not in (float,int) or not math.isfinite(x) for x in v)):
            return None,'malformed_target'
        values.append(tuple(v))
    if math.dist(pose.position_ned_m,values[0])>LOOK_AHEAD_M+1e-8:
        return None,'lookahead'
    return tuple(values),None


def known_route_advice(lease, now, pose, native, tf_digest, max_map_age):
    """Validate non-commanding Nav2 advice before locally recomputing motion."""
    if not isinstance(lease,dict) or not native or not tf_digest:
        return None
    if (lease.get('map_provenance')!='declared_sim_fixture'
            or lease.get('motion_source')!='known_nav2_route_advice'
            or lease.get('tf_sha256')!=tf_digest
            or type(lease.get('issued_ns')) is not int
            or not 0<=now-lease['issued_ns']<=KNOWN_ADVICE_AGE_NS
            or type(lease.get('map_source_ns')) is not int
            or not 0<=now-lease['map_source_ns']<=max_map_age
            or lease['map_source_ns']>native[0]
            or (lease['map_source_ns']==native[0]
                and lease.get('native_payload_sha256')!=native[1])):
        return None
    key=MapKey(native[0],'stage3_map',lease.get('clock_map_id'),native[1]+':'+tf_digest)
    if live_input_rejection(now,key,pose,max_map_age) is not None:
        return None
    path=lease.get('known_nav2_route_ned_m')
    goal=lease.get('goal_ned_m')
    if (not isinstance(path,list) or not 2<=len(path)<=400
            or any(not isinstance(p,list) or len(p)!=3
                   or any(type(x) not in (float,int) or not math.isfinite(x) for x in p)
                   for p in [*path,goal])
            or math.dist(path[-1][:2],goal[:2])>.11):
        return None
    return path,tuple(goal)


def interrupted_horizontal_force(swept, known_fixture, braking):
    # In the isolated B0 known-scene run the velocity used for damping can
    # have the wrong sign while still carrying a fresh status. A revoked
    # route must not amplify the resulting motion. Keep only depth actuation.
    if known_fixture or not swept or braking is None:
        return (0.,0.)
    from rolling_motion import velocity_wrench

    return velocity_wrench(braking[0],braking[1],(0.,0.),brake=True)


def bay_velocity_wrench(yaw, velocity_xy, displacement_ne):
    """Low-speed B0 3D trial, using only the currently admitted local target."""
    from rolling_motion import world_xy
    delta = world_xy(-yaw, displacement_ne)
    # Taper with horizontal distance, including near vertical segments.
    desired = delta * min(.9, .10 / max(np.linalg.norm(delta), 1e-12))
    force = 110. * (desired - np.asarray(velocity_xy))
    return force * min(1., 7. / max(np.linalg.norm(force), 1e-12))


def attach_controller(pilot, max_map_age, timeout_s=30., *, fixed_depth=False, swept=False,
                      known_fixture=False, constant_current=False,current_trim_body_n=None, depth_pi=False,
                      hold_trim=False, velocity_xy=False, relative_depth=False):
    """Reuse the survey node as the sole simulated wrench writer after survey."""
    from octomap_msgs.msg import Octomap
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from rolling_motion import MODE, admissible_motion, velocity_wrench, world_xy

    if velocity_xy and (fixed_depth or constant_current):
        raise ValueError('bay velocity control requires B0 3D tracking')
    if relative_depth and not hold_trim:
        raise ValueError('relative B0 guidance requires hold-only trim')
    if hold_trim and not depth_pi:
        raise ValueError('hold-only trim requires B0 depth PI')
    if depth_pi and (fixed_depth or constant_current):
        raise ValueError('continuous depth PI is restricted to B0 3D tracking')
    if swept and not fixed_depth:
        raise ValueError('swept guidance is restricted to the fixed-depth B0 lane')
    if known_fixture and not swept:
        raise ValueError('known-map handoff requires its isolated swept pilot')
    if constant_current and not known_fixture:
        raise ValueError('B1 current control requires the independently certified fixture')
    if current_trim_body_n is not None and not constant_current:
        raise ValueError('initial trim requires explicit B1 constant-current control')
    expected_map_provenance='declared_sim_fixture' if known_fixture else 'native_observation'
    goal_hold_ns=10_000_000_000 if known_fixture else 1_000_000_000
    current=CurrentTracking(current_trim_body_n) if constant_current else None
    if current is not None:
        yaw_p=float(pilot.position.Kp[-1,-1])
        yaw_d=float(pilot.position.Kd[-1,-1])

    lease,native,latest_map_ns,tf_digest,latest_tf_ns = None,None,0,None,0
    prior_tick,last_log,settled_since = 0,0,None
    last_reason = None
    stop_depth = None
    flat_depth = None
    fixture_check = checked_route = checked_pose = last_motion = None
    station = station_last_source = None
    hold_foundation = route_hold = None
    routed_once = False

    def read_lease(message):
        nonlocal lease
        try:
            lease=json.loads(message.data)
        except (ValueError,TypeError):
            lease=None

    def read_map(message):
        nonlocal native,latest_map_ns
        stamp=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        if stamp>=latest_map_ns:
            native=native_identity(message)
            latest_map_ns=stamp

    def read_tf(message):
        nonlocal tf_digest,latest_tf_ns
        for item in message.transforms:
            if (item.header.frame_id,item.child_frame_id)!=('stage3_map','stage3_odom'):
                continue
            tick=item.header.stamp.sec*1_000_000_000+item.header.stamp.nanosec
            if tick<latest_tf_ns:
                continue
            latest_tf_ns=tick
            q=item.transform.rotation
            p=item.transform.translation
            try:
                tf_digest=certificate_hash(Rotation.from_quat([q.x,q.y,q.z,q.w]),[p.x,p.y,p.z])
            except ValueError:
                tf_digest=None

    pilot.create_subscription(String,LEASE_TOPIC,read_lease,1)
    pilot.create_subscription(Octomap,MAP_TOPIC,read_map,qos_profile_sensor_data)
    pilot.create_subscription(TFMessage,TF_TOPIC,read_tf,100)

    def depth_wrench(target,depth,dt=0.,*,holding=False):
        error=target-depth[1]
        base=pilot.z_ff+pilot.z_p*error-pilot.z_d*pilot.pressure_velocity
        if depth_pi:
            # Keep the bounded survey buoyancy trim through short guidance gaps.
            # Navigation targets move with the vehicle. Only a fixed hold
            # after vertical motion settles can identify a trim error.
            integrate = not hold_trim or (holding and abs(pilot.pressure_velocity)<.02)
            trial=float(np.clip(pilot.z_integral+(error*dt if integrate else 0.),-.6,.6))
            output=base+pilot.z_i*trial
            if abs(output)<=pilot.z_max or output*error<0:
                pilot.z_integral=trial
            base+=pilot.z_i*pilot.z_integral
        return float(np.clip(base,-pilot.z_max,pilot.z_max))

    def known_checker(depth_target):
        nonlocal fixture_check,checked_route,checked_pose
        from flat_known_fixture import known_volume
        from flat_nav2 import slab_cells
        from rolling_flat import RollingFlat

        if fixture_check is None or abs(fixture_check.depth-depth_target)>1e-8:
            anchor=pilot.anchor
            base=known_volume(.10,anchor[:2],anchor[3],anchor[2])
            slab=slab_cells(base,depth_target,.43)
            identity=lambda p:p
            fixture_check=RollingFlat(base,slab,identity,identity,depth_target)
            checked_route=checked_pose=None
        return fixture_check

    def current_yaw(pose,velocity):
        # Hold the admitted mission anchor heading with the same P/D gains as
        # the configured survey position loop. No measured or simulated flow.
        error=math.remainder(pilot.anchor[3]-pose[5],math.tau)
        return float(np.clip(yaw_p*error-yaw_d*velocity[5],-.8,.8))

    def current_wrench(pose,vne,desired,dt,stamp,*,station=False):
        seeded=current.initialize_trim(pilot.anchor[3])
        if seeded is not None:
            pilot.report('b1_planar_trim_initialized',source_pose_ns=stamp,clock_map_id=current.epoch,
                         trim_body_n=seeded,initial_integral_ne_n=current.integral.tolist(),
                         anchor_yaw_rad=float(pilot.anchor[3]),scope='single_epoch_offline_plant_prior')
        return current.wrench(pose[5],vne,desired,dt,station=station)

    if current is not None:
        # Reuse a single force accumulator from the supported-release prefix
        # into navigation and later station hold. The prefix never commands a
        # translation: it regulates the admitted position used to create the
        # declared fixture grid before any Nav2 advice exists.
        original_position=pilot.position

        class AnchorController:
            def reset(self):
                original_position.reset()
                current.pause()

            def compute_control(self,target,pose,velocity,dt):
                zero=np.zeros(6)
                sample=pilot.admitted()
                if sample is None or pilot.pressure is None:
                    current.pause()
                    return zero,{}
                actual,vel,stamp=sample
                state=pilot.health[stamp]
                epoch=state.get('clock_map_id')
                vne=world_xy(actual[5],vel[:2])
                origin=np.asarray((*pilot.anchor[:2],pilot.anchor[2]))
                if (not epoch or state.get('full_state_valid') is not True
                        or state.get('truth_comparison') is not False
                        or state.get('feedback_source')!=selected_demo_feedback() or state.get('time_status')!='valid'
                        or state.get('source_ns')!=state.get('sample_time_session_ns')
                        or state.get('source_ns')!=stamp
                        or state.get('reason')!='selected_source_admitted'
                        or not 0<=pilot.tick-pilot.pressure[0]<=300_000_000
                        or time.monotonic()-pilot.pressure[2]>.5
                        or math.dist(actual[:2],origin[:2])>TERMINAL_EXIT_M
                        or abs(pilot.pressure[1]-actual[2])>.10
                        or not current.valid_velocity(epoch,stamp,actual[:2],vne)
                        or station_clearance(known_checker(origin[2]),actual,vel,origin) is not None):
                    current.pause()
                    return zero,{}
                zero[:2]=current_wrench(actual,vne,B1_STATION_POSITION_GAIN*(origin[:2]-actual[:2]),dt,stamp,station=True)
                zero[-1]=current_yaw(actual,vel)
                return zero,{}

        pilot.position=AnchorController()

    def stop(reason,depth,braking=None,*,binding=None):
        nonlocal settled_since,last_reason,stop_depth
        if stop_depth is None:
            stop_depth=flat_depth if fixed_depth else depth[1]
        # A STOP never follows a path depth target. Holding the measured depth
        # at handoff (or at interruption) prevents uncommanded buoyant ascent.
        xy = interrupted_horizontal_force(swept,known_fixture,braking)
        pilot.send(*xy,depth_wrench(stop_depth,depth,dt,holding=True),0.)
        if reason!=last_reason:
            pilot.report('live_bay_tracking_stop',reason=reason,depth_hold_m=stop_depth,
                         **({'binding':binding} if binding else {}))
            pilot.position.reset()
            if not depth_pi:
                pilot.z_integral=0.
        settled_since=None
        last_reason=reason

    def release_station(reason):
        nonlocal station,settled_since,station_last_source
        if station is not None:
            pilot.report('live_bay_station_released',reason=reason,goal_ned_m=station[0])
        station=settled_since=station_last_source=None

    def station_map_key(epoch):
        if native is None or not tf_digest or latest_tf_ns<native[0]-100_000_000:
            return None
        map_status=pilot.health.get(native[0],{})
        if (map_status.get('clock_map_id')!=epoch or map_status.get('full_state_valid') is not True
                or map_status.get('feedback_source')!=selected_demo_feedback()
                or map_status.get('truth_comparison') is not False):
            return None
        return MapKey(native[0],'stage3_map',epoch,native[1]+':'+tf_digest)

    def try_route_hold(now,state,pose,velocity,depth,vne,dt):
        """Hold a recent swept-safe pose. Old Nav2 motion is never reused."""
        nonlocal route_hold,last_log,last_reason,stop_depth,settled_since
        epoch=state.status.get('clock_map_id')
        key=station_map_key(epoch)
        if live_input_rejection(now,key,state,max_map_age) is not None:
            return False
        if route_hold is None:
            if hold_foundation is None:
                return False
            anchor,anchor_ns,anchor_epoch=hold_foundation
            if anchor_epoch!=epoch or not 0<=now-anchor_ns<=B1_HOLD_FOUNDATION_MAX_NS:
                return False
            start=now
        else:
            anchor,anchor_ns,anchor_epoch,start=route_hold
            if anchor_epoch!=epoch:
                route_hold=None
                return False
        if now-start>B1_ROUTE_HOLD_MAX_NS:
            pilot.abort('b1_route_advice_not_recovered_during_hold')
            return True
        if math.dist(pose[:2],anchor[:2])>TERMINAL_EXIT_M:
            return False
        # Cached coordinates are in the qualified local NED epoch, not in the
        # map frame. A changing map TF rejects old advice; it doesn't move the
        # declared local fixture. Require fresh independently paired map/TF
        # and redo the actual-to-anchor swept check every motion tick.
        if station_clearance(known_checker(anchor[2]),pose,velocity,anchor) is not None:
            return False
        new=route_hold is None
        if new:
            route_hold=(anchor,anchor_ns,anchor_epoch,start)
            current.pause()  # remove desired navigation velocity, retain learned current bias
        settled_since=None  # no mission-goal dwell while holding an interrupted route
        xy=current_wrench(pose,vne,B1_STATION_POSITION_GAIN*(np.asarray(anchor[:2])-pose[:2]),dt,state.source_ns,station=True)
        pilot.send(*xy,depth_wrench(flat_depth,depth),current_yaw(pose,velocity))
        if new or now-last_log>=200_000_000:
            pilot.report('live_bay_route_hold_acquired' if new else 'live_bay_route_hold_sample',
                         target_ned_m=anchor,actual_ned_m=pose[:3].tolist(),
                         foundation_source_ns=anchor_ns,source_pose_ns=state.source_ns,
                         map_source_ns=key.source_ns,tf_sha256=tf_digest,clock_map_id=epoch,
                         map_provenance=expected_map_provenance,command_frd_n=xy.tolist(),
                         integral_ne_n=current.integral.tolist())
            last_log=now
        last_reason=stop_depth=None
        return True

    def finish(goal_error,goal,duration):
        pilot.send()
        pilot.report('live_bay_goal_reached',goal_error_m=goal_error,fixed_depth_m=flat_depth,
                     goal_hold_ns=duration,map_provenance=expected_map_provenance,goal_ned_m=goal)
        pilot.report('run_finished',live_bay_tracking_completed=True,task_reference_completed=not pilot.loss,
                     loss_count=pilot.loss_count,recovery_count=pilot.recovery_count,paused_ns=pilot.paused_ns)
        pilot.exit_code=0

    dt=0.

    def step():
        nonlocal dt,prior_tick,last_log,settled_since,last_reason,stop_depth,flat_depth
        nonlocal fixture_check,checked_route,checked_pose,last_motion,station,station_last_source,routed_once
        nonlocal hold_foundation,route_hold
        now=pilot.tick
        if pilot.bad_clock or time.monotonic()-pilot.wall_tick>.5:
            return pilot.abort('live_bay_clock_stale_or_regressed')
        if now==prior_tick:
            return
        cycle_gap_ns=now-prior_tick if prior_tick else 20_000_000
        dt=min(.1,cycle_gap_ns/1e9)
        prior_tick=now
        if now-pilot.finished>=timeout_s*1e9:
            return pilot.abort('live_bay_tracking_timeout')
        depth=pilot.pressure
        if depth is None or not 0<=now-depth[0]<=300_000_000 or time.monotonic()-depth[2]>.5:
            return pilot.abort('live_bay_independent_depth_unavailable')
        if fixed_depth:
            if flat_depth is None:
                flat_depth=depth[1]
            if abs(flat_depth-depth[1])>.10:
                return stop('fixed_depth_deviation',depth)
        sample=pilot.admitted()
        if sample is None or not pilot.health:
            return stop('pose_unavailable',depth)
        pose,velocity,stamp=sample
        newest=pilot.health.get(stamp) if constant_current else pilot.health[next(reversed(pilot.health))]
        if newest is None:
            return stop('pose_status_unavailable',depth)
        state=LivePose(stamp,('local_ned','bluerov2/base_link'),tuple(pose[:3]),newest)
        binding=None
        braking=(pose[5],velocity[:2])
        epoch=newest.get('clock_map_id')
        if current is not None:
            vne=world_xy(pose[5],velocity[:2])
            if not epoch or not current.valid_velocity(epoch,stamp,pose[:2],vne):
                return stop('b1_velocity_inconsistent_with_position',depth)
            if abs(depth[1]-pose[2])>.10:
                return stop('independent_depth_inconsistent',depth)
            if station is not None:
                goal,acquired_epoch,acquired_tf=station
                if (epoch,tf_digest)!=(acquired_epoch,acquired_tf):
                    release_station('station_frame_changed')
                    return stop('station_frame_changed',depth)
                key=station_map_key(epoch)
                if reason:=live_input_rejection(now,key,state,max_map_age):
                    return stop('station_'+reason,depth)
                goal_error=math.dist(pose[:2],goal[:2])
                if goal_error>TERMINAL_EXIT_M:
                    release_station('outside_terminal_capture_radius')
                    return stop('outside_terminal_capture_radius',depth)
                if reason:=station_clearance(known_checker(goal[2]),pose,velocity,goal):
                    return stop('station_local_sweep_'+reason,depth)
                if (station_last_source is None or not 0<=stamp-station_last_source<=MAX_POSE_AGE_NS
                        or cycle_gap_ns>MAX_POSE_AGE_NS):
                    settled_since=None
                station_last_source=stamp
                settled=(goal_error<=GOAL_TOLERANCE_M
                         and np.linalg.norm(velocity[:3])<=SETTLED_SPEED_MPS)
                settled_since=(settled_since or now) if settled else None
                if settled_since is not None and now-settled_since>=goal_hold_ns:
                    return finish(goal_error,goal,now-settled_since)
                xy=current_wrench(pose,vne,B1_STATION_POSITION_GAIN*(np.asarray(goal[:2])-pose[:2]),dt,stamp,station=True)
                pilot.send(*xy,depth_wrench(flat_depth,depth),current_yaw(pose,velocity))
                if now-last_log>=200_000_000:
                    pilot.report('live_bay_station_sample',target_ned_m=goal,actual_ned_m=tuple(pose[:3]),
                                 source_pose_ns=stamp,map_source_ns=native[0],tf_sha256=tf_digest,
                                 clock_map_id=epoch,map_provenance=expected_map_provenance,
                                 velocity_frd_mps=velocity.tolist(),desired_ne_mps=current.desired.tolist(),
                                 command_frd_n=xy.tolist(),integral_ne_n=current.integral.tolist(),
                                 hold_since_ns=settled_since)
                    last_log=now
                last_reason=stop_depth=None
                return
        if known_fixture:
            advice=known_route_advice(lease,now,state,native,tf_digest,max_map_age)
            if advice is None:
                if current is not None and routed_once and try_route_hold(now,state,pose,velocity,depth,vne,dt):
                    return
                # First route computation can overlap the support release.
                # Continue holding the startup pocket, never advance the
                # route until the first Nav2 advice actually passes.
                if (current is not None and not routed_once and now-pilot.finished<=6_000_000_000
                        and live_input_rejection(now,station_map_key(epoch),state,max_map_age) is None):
                    origin=np.asarray((*pilot.anchor[:2],flat_depth))
                    if (math.dist(pose[:2],origin[:2])<=TERMINAL_EXIT_M
                            and station_clearance(known_checker(origin[2]),pose,velocity,origin) is None):
                        xy=current_wrench(pose,vne,B1_STATION_POSITION_GAIN*(origin[:2]-pose[:2]),dt,stamp,station=True)
                        pilot.send(*xy,depth_wrench(flat_depth,depth),current_yaw(pose,velocity))
                        if now-last_log>=200_000_000:
                            pilot.report('live_bay_startup_station_sample',source_pose_ns=stamp,
                                         map_source_ns=native[0],velocity_frd_mps=velocity.tolist(),
                                         command_frd_n=xy.tolist(),integral_ne_n=current.integral.tolist())
                            last_log=now
                        last_reason=stop_depth=None
                        return
                return stop('known_nav2_advice_unavailable',depth,braking)
            from flat_known_fixture import KNOWN_GOAL_NE

            route,goal=advice
            anchor=pilot.anchor
            expected=anchor[:2]+world_xy(anchor[3],KNOWN_GOAL_NE)
            if math.dist(goal[:2],expected)>1e-8:
                return stop('known_nav2_wrong_goal',depth,braking)
            routed_once=True
            if route_hold is not None:
                pilot.report('live_bay_route_hold_released',reason='fresh_nav2_advice',
                             start_source_ns=route_hold[3],source_pose_ns=stamp)
                route_hold=None
            checker=known_checker(goal[2])
            if (current is not None and station_map_key(epoch) is not None
                    and math.dist(goal[:2],pose[:2])<=TERMINAL_ENTRY_M
                    and station_clearance(checker,pose,velocity,goal) is None):
                station=(goal,epoch,tf_digest)
                pilot.report('live_bay_station_acquired',target_ned_m=goal,actual_ned_m=pose[:3].tolist(),
                             source_pose_ns=stamp,map_source_ns=native[0],tf_sha256=tf_digest,
                             clock_map_id=epoch,map_provenance=expected_map_provenance,
                             integral_ne_n=current.integral.tolist())
                # Always send a fresh locally certified command in the switch
                # tick. No old path command or controller reset is carried.
                xy=current_wrench(pose,vne,B1_STATION_POSITION_GAIN*(np.asarray(goal[:2])-pose[:2]),dt,stamp,station=True)
                pilot.send(*xy,depth_wrench(flat_depth,depth),current_yaw(pose,velocity))
                last_reason=stop_depth=None
                return
            if checked_route!=route:
                checked_route=route
                fixture_check.route=tuple(np.asarray(p) for p in route)
                checked_pose=None
            if checked_pose!=stamp:
                last_motion=fixture_check.step(pose[:3],pose[3:6],velocity,goal,path_only=True)
                checked_pose=stamp
            target,motion_source,_=last_motion
            if target is None:
                if (current is not None and motion_source=='motion_outside_envelope'
                        and station_clearance(checker,pose,velocity,pose[:3]) is None):
                    xy=current_wrench(pose,vne,np.zeros(2),dt,stamp,station=True)
                    pilot.send(*xy,depth_wrench(flat_depth,depth),current_yaw(pose,velocity))
                    settled_since=None
                    if now-last_log>=200_000_000:
                        pilot.report('live_bay_current_brake_sample',source_pose_ns=stamp,
                                     map_source_ns=native[0],velocity_frd_mps=velocity.tolist(),
                                     command_frd_n=xy.tolist(),integral_ne_n=current.integral.tolist())
                        last_log=now
                    last_reason=stop_depth=None
                    return
                return stop('known_local_sweep_'+motion_source,depth,braking)
            if current is not None and station_map_key(epoch) is not None:
                hold_foundation=((*pose[:2],goal[2]),stamp,epoch)
            allowed=target,goal
        else:
            allowed,binding=target_decision(lease,now,state,native,tf_digest,max_map_age)
        if swept and not known_fixture and (not admissible_motion(pose[3:6],velocity) or allowed is None
                      or lease.get('motion_model')!=MODE
                      or lease.get('map_provenance')!=expected_map_provenance
                      or lease.get('pose_attitude_rpy')!=list(pose[3:6])
                      or lease.get('pose_twist_frd')!=list(velocity)):
            return stop('swept_lease_missing_or_motion_outside_envelope',depth,braking)
        if allowed is None:
            return stop('no_current_certified_target',depth,binding=binding)
        if abs(depth[1]-pose[2])>.10:
            return stop('independent_depth_inconsistent',depth,braking)
        target,goal=allowed
        goal_error=math.dist(pose[:2],goal[:2]) if fixed_depth else math.dist(pose[:3],goal)
        at_goal=goal_error<=GOAL_TOLERANCE_M and np.linalg.norm(velocity[:3])<=SETTLED_SPEED_MPS
        if at_goal:
            settled_since=settled_since or now
        else:
            settled_since=None
        if current is None and settled_since is not None and now-settled_since>=goal_hold_ns:
            return finish(goal_error,goal,now-settled_since)
        if last_reason is not None or not last_log:
            pilot.position.reset()
            if not depth_pi:
                pilot.z_integral=0.
            pilot.report('live_bay_tracking_started',map_source_ns=lease['map_source_ns'])
        last_reason=None
        stop_depth=None
        target4=np.array((*target,pose[5]))
        planar_pose=pose.copy(); planar_pose[2]=target[2]
        planar_velocity=velocity.copy(); planar_velocity[2]=0.
        if current is not None:
            xy=current_wrench(pose,vne,.55*(np.asarray(target[:2])-pose[:2]),dt,stamp)
        elif swept:
            xy=velocity_wrench(pose[5],velocity[:2],np.asarray(target[:2])-pose[:2])
        elif velocity_xy:
            xy=bay_velocity_wrench(pose[5],velocity[:2],np.asarray(target[:2])-pose[:2])
        else:
            tau,_=pilot.position.compute_control(target4,planar_pose,planar_velocity,dt)
            # Limit this experimental lane independently of the larger survey wrench caps.
            xy=tuple(np.clip(tau[:2],-7.,7.))
        depth_target = flat_depth if fixed_depth else target[2]
        if relative_depth:
            # The certified step is expressed in odometry. Apply that difference
            # in the pressure datum only while the independent check passes.
            depth_target = depth[1] + (target[2] - pose[2])
        pilot.send(*xy,depth_wrench(depth_target,depth,dt),
                   current_yaw(pose,velocity) if current is not None else 0.)
        if now-last_log>=200_000_000:
            pilot.report('live_bay_tracking_sample',target_ned_m=target,goal_ned_m=goal,
                         actual_ned_m=tuple(pose[:3]),source_pose_ns=stamp,
                         map_source_ns=native[0] if known_fixture else lease['map_source_ns'],
                         map_provenance=expected_map_provenance)
            last_log=now

    pilot.after_survey=step
