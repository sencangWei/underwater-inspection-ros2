"""Short-lived, simulation-only setpoints from the current native map."""

import hashlib
import json
import math
import time

import numpy as np

from online_plan_handoff import LivePose, MapKey, live_input_rejection


LEASE_TOPIC = '/stage4/live_bay/guidance'
MAP_TOPIC = '/stage3/map/octomap_full'
TF_TOPIC = '/stage3/live_tf'
LEASE_AGE_NS = 120_000_000
LOOK_AHEAD_M = .16
GOAL_TOLERANCE_M = .10
SETTLED_SPEED_MPS = .05
KNOWN_ADVICE_AGE_NS = 500_000_000


def native_identity(msg):
    stamp = msg.header.stamp
    if (msg.id != 'ColorOcTree' or msg.binary or msg.header.frame_id != 'stage3_map' or not len(msg.data)
            or not math.isfinite(msg.resolution) or msg.resolution<=0.):
        return None
    return (stamp.sec*1_000_000_000+stamp.nanosec,
            hashlib.sha256(msg.data.tobytes()).hexdigest(),msg.resolution)


def certificate_hash(rotation, translation):
    return hashlib.sha256(np.r_[rotation.as_matrix().ravel(),translation].astype('>f8').tobytes()).hexdigest()


def follow_target(current, path, edge_free):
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
        fraction = min(1.,LOOK_AHEAD_M/gap) if gap else 1.
        target = tuple(a+fraction*(b-a) for a,b in zip(current,point))
        return target if edge_free(current,target) else None
    return None


def permitted_target(lease, now, pose, native, tf_digest, max_map_age):
    """No exact source state or newest map/TF identity means no motion."""
    if not isinstance(lease,dict) or pose is None or native is None or tf_digest is None:
        return None
    issued=lease.get('issued_ns')
    if (type(issued) is not int or not 0<=now-issued<=LEASE_AGE_NS
            or lease.get('pose_source_ns')!=pose.source_ns
            or lease.get('pose_ned_m')!=list(pose.position_ned_m)
            or lease.get('map_source_ns')!=native[0] or lease.get('native_payload_sha256')!=native[1]
            or lease.get('native_resolution_m')!=native[2]
            or lease.get('tf_sha256')!=tf_digest):
        return None
    key=MapKey(native[0],'stage3_map',lease.get('clock_map_id'),native[1]+':'+tf_digest)
    if live_input_rejection(now,key,pose,max_map_age) is not None:
        return None
    values=[]
    for name in ('target_ned_m','goal_ned_m'):
        v=lease.get(name)
        if (not isinstance(v,list) or len(v)!=3
                or any(type(x) not in (float,int) or not math.isfinite(x) for x in v)):
            return None
        values.append(tuple(v))
    if math.dist(pose.position_ned_m,values[0])>LOOK_AHEAD_M+1e-8:
        return None
    return tuple(values)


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


def attach_controller(pilot, max_map_age, timeout_s=30., *, fixed_depth=False, swept=False,
                      known_fixture=False):
    """Reuse the survey node as the sole simulated wrench writer after survey."""
    from octomap_msgs.msg import Octomap
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from rolling_motion import MODE, admissible_motion, velocity_wrench, world_xy

    if swept and not fixed_depth:
        raise ValueError('swept guidance is restricted to the fixed-depth B0 lane')
    if known_fixture and not swept:
        raise ValueError('known-map handoff requires its isolated swept pilot')
    expected_map_provenance='declared_sim_fixture' if known_fixture else 'native_observation'
    goal_hold_ns=10_000_000_000 if known_fixture else 1_000_000_000

    lease,native,latest_map_ns,tf_digest,latest_tf_ns = None,None,0,None,0
    prior_tick,last_log,settled_since = 0,0,None
    last_reason = None
    stop_depth = None
    flat_depth = None
    fixture_check = checked_route = checked_pose = last_motion = None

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

    def depth_wrench(target,depth):
        error=target-depth[1]
        return float(np.clip(pilot.z_ff+pilot.z_p*error-pilot.z_d*pilot.pressure_velocity,
                             -pilot.z_max,pilot.z_max))

    def stop(reason,depth,braking=None):
        nonlocal settled_since,last_reason,stop_depth
        if stop_depth is None:
            stop_depth=flat_depth if fixed_depth else depth[1]
        # A STOP never follows a path depth target. Holding the measured depth
        # at handoff (or at interruption) prevents uncommanded buoyant ascent.
        xy = interrupted_horizontal_force(swept,known_fixture,braking)
        pilot.send(*xy,depth_wrench(stop_depth,depth),0.)
        if reason!=last_reason:
            pilot.report('live_bay_tracking_stop',reason=reason,depth_hold_m=stop_depth)
            pilot.position.reset()
            pilot.z_integral=0.
        settled_since=None
        last_reason=reason

    def step():
        nonlocal prior_tick,last_log,settled_since,last_reason,stop_depth,flat_depth
        nonlocal fixture_check,checked_route,checked_pose,last_motion
        now=pilot.tick
        if pilot.bad_clock or time.monotonic()-pilot.wall_tick>.5:
            return pilot.abort('live_bay_clock_stale_or_regressed')
        if now==prior_tick:
            return
        dt=min(.1,(now-prior_tick)/1e9) if prior_tick else .02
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
        newest=pilot.health[next(reversed(pilot.health))]
        state=LivePose(stamp,('local_ned','bluerov2/base_link'),tuple(pose[:3]),newest)
        braking=(pose[5],velocity[:2])
        if known_fixture:
            advice=known_route_advice(lease,now,state,native,tf_digest,max_map_age)
            if advice is None:
                return stop('known_nav2_advice_unavailable',depth,braking)
            from flat_known_fixture import KNOWN_GOAL_NE, known_volume
            from flat_nav2 import slab_cells
            from rolling_flat import RollingFlat

            route,goal=advice
            anchor=pilot.anchor
            expected=anchor[:2]+world_xy(anchor[3],KNOWN_GOAL_NE)
            if math.dist(goal[:2],expected)>1e-8:
                return stop('known_nav2_wrong_goal',depth,braking)
            if fixture_check is None:
                base=known_volume(.10,anchor[:2],anchor[3],anchor[2])
                slab=slab_cells(base,goal[2],.43)
                identity=lambda p:p
                fixture_check=RollingFlat(base,slab,identity,identity,goal[2])
            if checked_route!=route:
                checked_route=route
                fixture_check.route=tuple(np.asarray(p) for p in route)
                checked_pose=None
            if checked_pose!=stamp:
                last_motion=fixture_check.step(pose[:3],pose[3:6],velocity,goal,path_only=True)
                checked_pose=stamp
            target,motion_source,_=last_motion
            if target is None:
                return stop('known_local_sweep_'+motion_source,depth,braking)
            allowed=target,goal
        else:
            allowed=permitted_target(lease,now,state,native,tf_digest,max_map_age)
        if swept and not known_fixture and (not admissible_motion(pose[3:6],velocity) or allowed is None
                      or lease.get('motion_model')!=MODE
                      or lease.get('map_provenance')!=expected_map_provenance
                      or lease.get('pose_attitude_rpy')!=list(pose[3:6])
                      or lease.get('pose_twist_frd')!=list(velocity)):
            return stop('swept_lease_missing_or_motion_outside_envelope',depth,braking)
        if allowed is None:
            return stop('no_current_certified_target',depth)
        if abs(depth[1]-pose[2])>.10:
            return stop('independent_depth_inconsistent',depth,braking)
        target,goal=allowed
        goal_error=math.dist(pose[:2],goal[:2]) if fixed_depth else math.dist(pose[:3],goal)
        at_goal=goal_error<=GOAL_TOLERANCE_M and np.linalg.norm(velocity[:3])<=SETTLED_SPEED_MPS
        if at_goal:
            settled_since=settled_since or now
        else:
            settled_since=None
        if settled_since is not None and now-settled_since>=goal_hold_ns:
            pilot.send()
            pilot.report('live_bay_goal_reached',goal_error_m=goal_error,fixed_depth_m=flat_depth,
                         goal_hold_ns=now-settled_since,
                         map_provenance=expected_map_provenance)
            pilot.report('run_finished',live_bay_tracking_completed=True,task_reference_completed=not pilot.loss,
                         loss_count=pilot.loss_count,recovery_count=pilot.recovery_count,paused_ns=pilot.paused_ns)
            pilot.exit_code=0
            return
        if last_reason is not None or not last_log:
            pilot.position.reset()
            pilot.z_integral=0.
            pilot.report('live_bay_tracking_started',map_source_ns=lease['map_source_ns'])
        last_reason=None
        stop_depth=None
        target4=np.array((*target,pose[5]))
        planar_pose=pose.copy(); planar_pose[2]=target[2]
        planar_velocity=velocity.copy(); planar_velocity[2]=0.
        if swept:
            xy=velocity_wrench(pose[5],velocity[:2],np.asarray(target[:2])-pose[:2])
        else:
            tau,_=pilot.position.compute_control(target4,planar_pose,planar_velocity,dt)
            # Limit this experimental lane independently of the larger survey wrench caps.
            xy=tuple(np.clip(tau[:2],-7.,7.))
        pilot.send(*xy,depth_wrench(flat_depth if fixed_depth else target[2],depth),0.)
        if now-last_log>=200_000_000:
            pilot.report('live_bay_tracking_sample',target_ned_m=target,goal_ned_m=goal,
                         actual_ned_m=tuple(pose[:3]),source_pose_ns=stamp,
                         map_source_ns=native[0] if known_fixture else lease['map_source_ns'],
                         map_provenance=expected_map_provenance)
            last_log=now

    pilot.after_survey=step
