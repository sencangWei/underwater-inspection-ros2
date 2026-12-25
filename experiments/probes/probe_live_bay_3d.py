"""Query live B0 bay maps in the final task window without publishing anything."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
from nav_msgs.msg import Odometry
from octomap_msgs.msg import Octomap
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools/export'))
from export_b0_octomap_3d import check_native_file, map_stamp
from local_mapping_odom import admitted_stamp, source_ns
from project_guarded_native_b0 import RUNTIME, compile_decoder
from run_native_3d_plan import CLEARANCE_M, CertifiedSpace, FLIP, load_leaves, query
from volume_planner import EndpointSpace
from import_octomap_leaves import load_native_binary_leaves
from online_plan_handoff import (LivePose, MapKey, admit_route, live_input_rejection,
                                 request_from_live_pose, selected_demo_feedback)
from online_bay_tracking import LEASE_TOPIC, certificate_hash, follow_target, native_identity
from volume_planner import FixedDepthSpace


MAP = '/stage3/map/octomap_full'
PRIVATE_TF = '/stage3/live_tf'
STATUS = '/stage2/feedback/status'
ODOM = '/stage3/provisional/odometry'
ROUTED_ODOM = '/stage2/feedback/odometry'
ENDPOINTS = ((.85, -.15, 3.25), (2.40, 1.10, 3.25))
PERIOD_NS = 1_000_000_000
BRACKET_NS = 100_000_000
TASK_LEAD_NS = 8_000_000_000
TAIL_NS = 2_000_000_000
DEMO_TAIL_NS = 4_000_000_000
FLAT_SLAB_HALF_HEIGHT_M = .40


def stable_alignment(transforms, stamp):
    low = max((t for t in transforms if stamp-BRACKET_NS<=t<=stamp),default=None)
    high = min((t for t in transforms if stamp<=t<=stamp+BRACKET_NS),default=None)
    if low is None or high is None:
        return None
    r,t = transforms[low]
    other_r,other_t = transforms[high]
    if same_alignment((r,t),(other_r,other_t)):
        return r,t,(low,high)
    return None


def same_alignment(a, b):
    return ((a[0].inv()*b[0]).magnitude()<=1e-8
            and np.allclose(a[1],b[1],atol=1e-8,rtol=0))


def live_request(now, stamp, message, alignment, transforms, epoch, pose, max_map_age_ns):
    """Bind the current routed start to the same admitted map epoch and TF gauge."""
    r,t,bracket = alignment
    payload = hashlib.sha256(message.data.tobytes()).hexdigest()
    tf_revision = hashlib.sha256(np.r_[r.as_matrix().ravel(),t].astype('>f8').tobytes()).hexdigest()
    key = MapKey(stamp,message.header.frame_id,epoch,payload+':'+tf_revision)
    if reason := live_input_rejection(now,key,pose,max_map_age_ns):
        return None,reason
    at_pose = stable_alignment(transforms,pose.source_ns)
    if at_pose is None:
        return None,'current_pose_tf_unbracketed'
    if (not same_alignment(alignment,at_pose)
            or any(not same_alignment(alignment,v) for tick,v in transforms.items()
                   if bracket[0]<=tick<=at_pose[2][-1])):
        return None,'map_to_odom_changed_since_snapshot'
    return request_from_live_pose(now,key,pose,max_map_age_ns=max_map_age_ns),None


def decode_volume(decoder, message, *, binary=False):
    data = message.data.tobytes()
    with TemporaryDirectory(prefix='b0-live-3d-query-') as path:
        files = [Path(path)/name for name in ('payload.bin','native.ot','leaves')]
        files[0].write_bytes(data)
        subprocess.run([str(decoder),str(message.resolution),*map(str,files),
                        *(['--binary-leaves'] if binary else [])],
                       check=True,capture_output=True,timeout=2.5)
        check_native_file(files[1],data)
        read_leaves=load_native_binary_leaves if binary else load_leaves
        return read_leaves(files[2],message.resolution,message.header.frame_id)


def decode_and_query(decoder, message, alignment, task, request=None, endpoint_clearance=False):
    stamp,receipt,start,finish = task
    r,t,bracket = alignment
    data = message.data.tobytes()
    volume=decode_volume(decoder,message)
    cert=(EndpointSpace if endpoint_clearance else CertifiedSpace)(volume,CLEARANCE_M)
    endpoints = ENDPOINTS if request is None else (request.start_ned_m,ENDPOINTS[1])
    a,b=(FLIP*(r.apply(FLIP*np.asarray(p))+t) for p in endpoints)
    three=query(volume,a,b,cert=cert)
    if not (cert.contains(a) and cert.contains(b)):
        fixed=dict(result='STOP',start_certified=cert.contains(a),goal_certified=cert.contains(b))
    elif volume.index(a)[2]!=volume.index(b)[2]:
        fixed=dict(result='not_comparable_native_layer',start_certified=True,goal_certified=True)
    else:
        z=(a[2]+b[2])*.5
        fixed=query(volume,[a[0],a[1],z],[b[0],b[1],z],fixed=True,cert=cert)
    local=[(FLIP*r.inv().apply(FLIP*np.asarray(p)-t)).tolist() for p in three['path_ned_m']]
    if request is not None and local:
        # The native planner certifies the exact transformed start. Retain its
        # original local value instead of leaking inverse-transform rounding.
        local[0] = list(request.start_ned_m)
    row = dict(kind='live_map_query',source_stamp_ns=stamp,query_dispatched_source_ns=receipt,
                task_started_source_ns=start,task_finished_source_ns_when_dispatched=finish,
                source_pose_admission_exact=True,map_from_odom_bracket_ns=bracket,
                clearance_m=CLEARANCE_M,native_resolution_m=volume.step,
                native_payload_sha256=hashlib.sha256(data).hexdigest(),
                truth_in_map=False,published_commands=False,
                fixed_depth=fixed,three_d=three,path_local_ned_m=local)
    if request is None:
        row['frozen_local_ned_endpoints'] = ENDPOINTS
    else:
        row.update(query_start_source='exact_admitted_svin2',query_start_pose_source_ns=request.pose_source_ns,
                   query_endpoints_local_ned_m=endpoints,clock_map_id=request.map_key.clock_map_id,
                   map_alignment_revision=request.map_key.revision,
                   authorized_for_control=False)
    return row


def drop_start_voxel_center(path, cert):
    """The A* connector should not act as a stop point if the next leg is clear."""
    volume=cert.volume
    if (len(path)>2 and path[1]==volume.center(volume.index(path[0]))
            and cert.edge_free(path[0],path[2])):
        return [path[0],*path[2:]]
    return path


def certify_tracking_map(decoder,message,alignment,task,request,path,endpoint_clearance=False):
    r,t,_=alignment
    started=perf_counter()
    volume=decode_volume(decoder,message,binary=True)
    decoded=perf_counter()
    cert=(EndpointSpace(volume, CLEARANCE_M, lazy=bool(path)) if endpoint_clearance
          else CertifiedSpace(volume, CLEARANCE_M))
    prepared=perf_counter()
    world=lambda p: FLIP*(r.apply(FLIP*np.asarray(p))+t)
    local=lambda p: tuple(FLIP*r.inv().apply(FLIP*np.asarray(p)-t))
    # Each worker owns one decoded map and one fixed transform. Never carry
    # clearance results to a different snapshot or round the endpoint keys.
    @lru_cache(maxsize=128)
    def checked_edge(a, b):
        return cert.edge_free(world(a),world(b))

    def edge(a,b):
        return checked_edge(tuple(a),tuple(b))

    if not path or follow_target(request.start_ned_m,path,edge) is None:
        planning=query(volume,world(request.start_ned_m),world(ENDPOINTS[1]),cert=cert)
        path=tuple(local(p) for p in drop_start_voxel_center(planning['path_ned_m'],cert))
        if path:
            path=(request.start_ned_m,*path[1:])
            handoff=admit_route(task[1],request,path,request.map_key,
                LivePose(request.pose_source_ns,('local_ned','bluerov2/base_link'),request.start_ned_m,
                task[4]),max_map_age_ns=task[5],max_join_m=.20,edge_free=edge)
            path=handoff.path_ned_m
    return (path,edge,dict(decode_ms=round((decoded-started)*1000,1),
                          clearance_ms=round((prepared-decoded)*1000,1),
                          path_ms=round((perf_counter()-prepared)*1000,1)))


def flat_plane_margin(volume, start, normal, body_half_height=FLAT_SLAB_HALF_HEIGHT_M):
    # A body-depth band is tilted slightly if map->odom has roll/pitch.
    # Cover the full tilted band with the axis-aligned slab the map supplies.
    slope=-normal[:2]/normal[2]
    edges=np.stack((volume.origin[:2],
                    volume.origin[:2]+volume.step*np.asarray(volume.voxels.shape[:2])))
    radius=np.max(abs(edges-start[:2]),axis=0)
    return slope,body_half_height/abs(normal[2])+float(abs(slope)@radius)


def certify_flat_tracking_map(decoder,message,alignment,request,goal,planner,*,rolling=False,
                              known_anchor=None):
    """Authorize only Nav2 paths whose edges pass the exact measured slab."""
    from flat_nav2 import slab_cells

    r,t,_ = alignment
    normal = FLIP*r.apply((0.,0.,1.))
    if normal[2]>-.95:
        return (), None, dict(planner='SmacPlanner2D', result='nonhorizontal_map_alignment')
    world = lambda p: FLIP*(r.apply(FLIP*np.asarray(p))+t)
    local = lambda p: tuple(FLIP*r.inv().apply(FLIP*np.asarray(p)-t))
    started = perf_counter()
    start = world((*request.start_ned_m[:2],goal[2]))
    end = world(goal)
    end[2]=start[2]
    if known_anchor is None:
        volume = decode_volume(decoder,message,binary=True)
    else:
        from flat_known_fixture import known_volume
        n,e,d,yaw=known_anchor
        anchor=world((n,e,d))
        ray=world((n+math.cos(yaw),e+math.sin(yaw),d))-anchor
        volume=known_volume(float(message.resolution),tuple(anchor[:2]),math.atan2(ray[1],ray[0]),
                            float(anchor[2]))
    decoded=perf_counter()
    # Extra 3 cm accounts for the allowed tilt of the actual vehicle, as
    # distinct from the map gauge tilt covered by flat_plane_margin.
    slope,half_height=flat_plane_margin(volume,start,normal,.43 if rolling else FLAT_SLAB_HALF_HEIGHT_M)
    slab = slab_cells(volume,float(start[2]),half_height)
    if rolling:
        from rolling_flat import RollingFlat
        def free_center(p):
            x,y,_=volume.index(p)
            return bool(0<=x<slab.shape[0] and 0<=y<slab.shape[1] and slab[x,y]==0)
        start_known,goal_known=free_center(start),free_center(end)
        route=()
        if start_known and goal_known:
            raw=planner.plan(volume,request.map_key.source_ns,start,end,half_height_m=half_height)
            route=tuple(np.asarray(local(p)) for p in raw)
            nav2_status=getattr(planner,'last_status',None)
        else:
            planner.publish_grid(volume,request.map_key.source_ns,float(start[2]),half_height)
            nav2_status='start_center_unknown' if not start_known else 'goal_center_unknown'
        return route,RollingFlat(volume,slab,world,local,goal[2],route),dict(
            planner='SmacPlanner2D_and_rolling_local',result='swept_map_ready',
            map_provenance='declared_sim_fixture' if known_anchor is not None else 'native_observation',
            nav2_status=nav2_status,
            start_center_known=start_known, goal_center_known=goal_known,
            start_map_ned_m=start.tolist(),goal_map_ned_m=end.tolist(),
            projected_slab_half_height_m=half_height,observed_free_flat_cells=int((slab==0).sum()))
    cert = FixedDepthSpace(volume,slab,CLEARANCE_M)
    edge = lambda a,b: cert.edge_free(world(a),world(b))
    prepared=perf_counter()
    note = dict(planner='SmacPlanner2D', start_certified=cert.contains(start),
                goal_certified=cert.contains(end), direct_certified=cert.edge_free(start,end),
                start_map_ned_m=start.tolist(),goal_map_ned_m=end.tolist(),
                projected_slab_half_height_m=half_height,
                observed_free_flat_cells=int((slab==0).sum()),
                occupied_flat_cells=int((slab==1).sum()),
                safe_flat_cells=int(cert.safe.sum()), decode_ms=round((decoded-started)*1000,1),
                clearance_ms=round((prepared-decoded)*1000,1))
    if not note['start_certified'] or not note['goal_certified']:
        planner.publish_grid(volume,request.map_key.source_ns,float(start[2]),half_height)
        return (), edge, dict(note,result='uncertified_endpoint')
    native = planner.plan(volume,request.map_key.source_ns,start,end,half_height_m=half_height)
    on_plane = lambda p: (*p[:2],float(start[2]+slope@(np.asarray(p[:2])-start[:2])))
    candidate=(request.start_ned_m,*(local(on_plane(p)) for p in native),goal) if native else ()
    if candidate and any(not edge(a,b) for a,b in zip(candidate,candidate[1:])):
        return (),edge,dict(note,result='nav2_path_rejected_by_native_slab')
    if candidate:
        # Native Nav2 may return its own explicit start as the first point.
        unique=[candidate[0]]
        for p in candidate[1:]:
            if math.dist(unique[-1],p)>1e-6:
                unique.append(p)
        candidate=tuple(unique)
    return candidate,edge,dict(note,result='certified_nav2_path' if candidate else 'nav2_no_path',
                               nav2_status=planner.last_status,
                               path_ms=round((perf_counter()-prepared)*1000,1))


def latest_task(path):
    if not path.is_file():
        return None,None
    start,finish=None,None
    for line in path.read_text().splitlines():
        try:
            event=json.loads(line)
        except json.JSONDecodeError:  # pilot may be appending this last row
            continue
        if event.get('event')=='task_started':
            start=event['source_ns']
        if event.get('event')=='task_finished':
            finish=event['source_ns']
    return start,finish


def flat_anchor_from_task(path, start):
    for line in path.read_text().splitlines():
        try:
            event=json.loads(line)
        except json.JSONDecodeError:
            continue
        if (event.get('source_ns')==start and event.get('event')=='task_started'
                and event.get('feedback_source')==selected_demo_feedback()):
            anchor=event.get('anchor')
            if (not isinstance(anchor,list) or len(anchor)!=4
                    or any(type(x) not in (float,int) or not math.isfinite(x) for x in anchor)):
                return None
            return tuple(anchor)
    return None


def flat_goal_from_task(path, start, offset):
    anchor=flat_anchor_from_task(path,start)
    if anchor is None:
        return None
    n,e,_,yaw=anchor
    x,y=offset
    return (n+math.cos(yaw)*x-math.sin(yaw)*y,e+math.sin(yaw)*x+math.cos(yaw)*y)


class Observer(Node):
    def __init__(self, args, decoder, output):
        super().__init__('stage3_live_bay_3d_probe')
        self.pilot=args.pilot
        self.task_ns=round(args.task_seconds*1e9)
        self.tail_ns=DEMO_TAIL_NS if args.observe_demo_tail else TAIL_NS
        self.actual_start=args.start_from_admitted_pose
        self.tracking=getattr(args,'tracking_guidance',False)
        self.endpoint_clearance=args.endpoint_clearance
        self.dispatch_pose=args.dispatch_pose
        self.preview_turn=args.preview_turn
        self.completed_task=None
        self.dispatched_pose=None
        self.replan_on_native_map=args.replan_on_native_map
        self.rolling_flat=args.flat_swept_clearance
        self.known_fixture=args.flat_known_fixture
        self.known_anchor=None
        self.flat_planner=None
        self.flat_goal=None
        self.flat_goal_offset=None
        if args.flat_nav2:
            from flat_nav2 import FlatNav2
            from flat_survey_reference import FLAT_GOAL_NE
            self.flat_planner=FlatNav2(known_fixture=self.known_fixture)
            self.flat_goal_offset=FLAT_GOAL_NE
            if self.known_fixture:
                from flat_known_fixture import KNOWN_GOAL_NE
                self.flat_goal_offset=KNOWN_GOAL_NE
        self.max_map_age_ns=(args.live_map_max_age_ms or 0)*1_000_000
        self.decoder,self.output=decoder,output
        self.maps=deque(maxlen=12)
        self.transform={}
        self.admitted=deque(maxlen=480)
        self.poses=deque(maxlen=480)
        self.running=None
        self.last_job=0
        self.map_epochs={}
        self.routed_poses={}
        self.routed_motion={}
        self.latest_status=None
        self.last_rejection=None
        self.pool=ThreadPoolExecutor(max_workers=1)
        self.latest_native=None
        self.latest_tracking_message=None
        self.track_cache=None
        self.track_running=None
        self.track_path=()
        self.track_job_identity=None
        self.track_attempt=None
        self.track_epoch=None
        self.track_plane_depth=None
        self.rolling_step_key,self.rolling_step=None,None
        self.track_last_event=None
        if self.tracking:
            self.guidance=self.create_publisher(String,LEASE_TOPIC,1)
            self.track_pool=ThreadPoolExecutor(max_workers=1)
            if self.dispatch_pose:
                # The worker signals completion. State and leases stay on the executor thread.
                self.track_ready=self.create_guard_condition(self.track)
            self.create_timer(.025,self.track)
        self.create_subscription(Octomap,MAP,self.on_map,qos_profile_sensor_data)
        self.create_subscription(TFMessage,PRIVATE_TF,self.on_tf,100)
        self.create_subscription(String,STATUS,self.on_status,qos_profile_sensor_data)
        self.create_subscription(Odometry,ODOM,self.on_pose,qos_profile_sensor_data)
        if self.actual_start:
            self.create_subscription(Odometry,ROUTED_ODOM,self.on_routed_pose,qos_profile_sensor_data)
        self.create_timer(.10,self.schedule)

    def persist(self, row):
        self.output.write(json.dumps(row,allow_nan=False)+'\n')
        self.output.flush()

    def on_map(self, message):
        # Startup can legitimately publish a structurally empty native map.
        if len(message.data):
            self.maps.append((map_stamp(message),message))
        if self.tracking:
            newest=native_identity(message)
            if (newest is None or self.latest_native is None
                    or newest[0]>=self.latest_native[0]):
                self.latest_native=newest
                self.latest_tracking_message=message if newest is not None else None
                if newest is not None and self.dispatch_pose and self.completed_task is not None:
                    self.track()

    def track_event(self,now,event,stamp=None,**details):
        key=(event,stamp,details.get('reason'))
        if self.track_last_event==key:
            return
        self.track_last_event=key
        self.persist(dict(kind='tracking_'+event,source_ns=now,source_stamp_ns=stamp,**details))

    def dispatch_ready_pose(self):
        # Either subscription may arrive first. Reuse track() so map, TF,
        # pose validity, goal and every edge are checked on each dispatch.
        if not self.dispatch_pose or self.completed_task is None:
            return
        status=self.latest_status or {}
        stamp=admitted_stamp(status)
        key=(status.get('clock_map_id'),stamp)
        if stamp is None or stamp not in self.routed_poses or key==self.dispatched_pose:
            return
        self.dispatched_pose=key
        self.track()

    def track(self):
        start,finish=getattr(self,'completed_task',None) or latest_task(self.pilot)
        if finish is None:
            return
        if getattr(self,'dispatch_pose',False):
            self.completed_task=(start,finish)
        now=self.get_clock().now().nanoseconds
        status=self.latest_status or {}
        epoch=status.get('clock_map_id')
        if self.track_epoch!=epoch:
            self.track_epoch=epoch
            self.track_path=()
            self.track_cache=None
            self.track_attempt=None
            self.track_plane_depth=None
        if self.track_running is not None and self.track_running.done():
            job_stamp,job_start=self.track_job_started
            try:
                result=self.track_running.result()
                self.track_event(now,'job_completed',job_stamp,
                                 runtime_ms=round((perf_counter()-job_start)*1000,1),
                                 latest_native_ns=self.latest_native[0] if self.latest_native else None,
                                 path_points=len(result[0]),**result[2])
                if self.track_job_identity[1]==epoch:
                    self.track_cache=result[:2]
                    self.track_path=self.track_cache[0]
            except (ValueError,OSError,RuntimeError,subprocess.SubprocessError) as error:
                self.track_event(now,'job_failed',job_stamp,reason=str(error))
                self.track_cache=None
                self.track_path=()
            self.track_running=None
        newest=self.latest_native
        if newest is None:
            self.track_event(now,'waiting',reason='native_map_unavailable')
            return
        stamp,digest,resolution=newest
        msg=self.latest_tracking_message
        alignment=stable_alignment(self.transform,stamp)
        if msg is None or alignment is None:
            self.track_event(now,'waiting',stamp,reason='map_tf_unbracketed')
            return
        pose_ns=status.get('source_ns')
        value=self.routed_poses.get(pose_ns)
        pose=LivePose(pose_ns,*value,status) if value is not None else None
        request,reason=live_request(now,stamp,msg,alignment,self.transform,
                                    self.map_epochs.get(stamp),pose,self.max_map_age_ns)
        if reason:
            self.track_event(now,'waiting',stamp,reason=reason,pose_source_ns=pose_ns)
            return
        current=(request.map_key.revision,epoch,resolution)
        path,edge=self.track_cache or ((),None)
        pos=request.start_ned_m
        flat=getattr(self,'flat_planner',None)
        rolling=getattr(self,'rolling_flat',False)
        known=getattr(self,'known_fixture',False)
        if flat is not None:
            if self.flat_goal is None:
                self.flat_goal=flat_goal_from_task(self.pilot,start,self.flat_goal_offset)
                if self.flat_goal is None:
                    self.track_event(now,'waiting',stamp,reason='survey_anchor_unavailable')
                    return
                if known:
                    self.known_anchor=flat_anchor_from_task(self.pilot,start)
            # Equal measured bytes and equal TF describe the same geometry.
            # Rolling leases still bind to the newest source stamp below.
            if not rolling:
                current=(*current,stamp)
            elif known:
                # The isolated known field does not change with RTAB geometry.
                # Native-map liveness and exact source stamps are still required.
                current=(certificate_hash(*alignment[:2]),epoch,resolution)
            if self.track_plane_depth is None:
                self.track_plane_depth=pos[2]
            if abs(self.track_plane_depth-pos[2])>.10:
                self.track_event(now,'waiting',stamp,reason='fixed_depth_estimate_deviation')
                return
        goal=(*self.flat_goal,self.track_plane_depth) if flat is not None else ENDPOINTS[1]
        motion=motion_source=check=None
        if rolling:
            motion=self.routed_motion.get(pose_ns)
            if self.track_job_identity==current and edge is not None and motion is not None:
                if known:
                    target,motion_source=(pos,'known_nav2_route_advice') if path else (None,'known_nav2_route_unavailable')
                else:
                    step_key=(current,pose_ns,edge)
                    if self.rolling_step_key!=step_key:
                        self.rolling_step_key=step_key
                        self.rolling_step=edge.step(pos,*motion,goal)
                    target,motion_source,check=self.rolling_step
            else:
                target=None
        else:
            target=(follow_target(pos,path,edge,preview_turn=getattr(self,'preview_turn',False))
                    if self.track_job_identity==current and path else None)
        # The first post-survey pose can be just outside a certified voxel.
        # On the same exact snapshot retry a failed route only after observed
        # motion and a minimum source-time interval, never on every timer.
        retry=(self.track_attempt is not None and target is None and now-self.track_attempt[0]>=250_000_000
               and math.dist(pos,self.track_attempt[1])>=.03)
        if known and not path and self.track_attempt is not None:
            retry=now-self.track_attempt[0]>=500_000_000
        if self.track_running is None and (self.track_job_identity!=current or retry):
            self.track_job_identity=current
            self.track_attempt=(now,pos)
            self.track_job_started=(stamp,perf_counter())
            self.track_cache=None
            seed_path=() if flat is not None or self.replan_on_native_map else self.track_path
            self.track_event(now,'job_dispatched',stamp,pose_source_ns=pose_ns,start_ned_m=pos,
                             reused_path_candidate=bool(seed_path))
            if flat is not None:
                self.track_running=self.track_pool.submit(certify_flat_tracking_map,self.decoder,msg,alignment,
                                                           request,goal,flat,rolling=rolling,
                                                           known_anchor=self.known_anchor if known else None)
            else:
                task=(stamp,now,start,finish,status,self.max_map_age_ns)
                self.track_running=self.track_pool.submit(certify_tracking_map,self.decoder,msg,alignment,task,
                                                           request,seed_path,getattr(self, "endpoint_clearance", False))
                if getattr(self,'dispatch_pose',False):
                    self.track_running.add_done_callback(lambda job: self.track_ready.trigger())
            return
        if target is None:
            reason='job_running' if self.track_running else motion_source or 'no_certified_target'
            self.track_event(now,'waiting',stamp,reason=reason,
                             new_unknown_cells=check.new_unknown_cells if check is not None else None)
            return
        row=dict(issued_ns=now,pose_source_ns=pose_ns,pose_ned_m=pos,map_source_ns=stamp,
                 native_payload_sha256=digest,native_resolution_m=resolution,
                 tf_sha256=certificate_hash(*alignment[:2]),clock_map_id=epoch,
                 target_ned_m=target,goal_ned_m=goal)
        if rolling:
            from rolling_motion import MODE
            row.update(motion_model=MODE,pose_attitude_rpy=motion[0],pose_twist_frd=motion[1],
                       motion_source=motion_source,
                       initial_only_unknown_cells=check.initial_only_unknown_cells if check else None,
                       map_provenance='declared_sim_fixture' if known else 'native_observation')
        if known:
            # Advice only. The pilot never applies this target and instead
            # checks the route using its latest exact admitted pose locally.
            row['known_nav2_route_ned_m']=[p.tolist() for p in path]
        self.guidance.publish(String(data=json.dumps(row,allow_nan=False)))
        self.track_event(now,'lease_published',stamp,pose_source_ns=pose_ns,target_ned_m=target)

    def on_tf(self, message):
        for item in message.transforms:
            if (item.header.frame_id,item.child_frame_id)!=('stage3_map','stage3_odom'):
                continue
            s=source_ns(item.header.stamp)
            q=item.transform.rotation
            p=item.transform.translation
            rotation=Rotation.from_quat([q.x,q.y,q.z,q.w])
            self.transform[s]=(rotation,np.array([p.x,p.y,p.z]))
        if len(self.transform)>400:
            cutoff=sorted(self.transform)[-300]
            self.transform={s:v for s,v in self.transform.items() if s>=cutoff}

    def on_status(self, msg):
        row=json.loads(msg.data)
        if self.actual_start:
            previous=self.latest_status
            if previous is not None and previous.get('clock_map_id')!=row.get('clock_map_id'):
                self.routed_poses.clear()
                self.routed_motion.clear()
                self.map_epochs.clear()
                self.maps.clear()
                self.transform.clear()
                self.admitted.clear()
                self.poses.clear()
            self.latest_status=row
        if (s:=admitted_stamp(row)) is not None:
            self.admitted.append(s)
            if self.actual_start:
                self.map_epochs[s]=row.get('clock_map_id')
                if len(self.map_epochs)>480:
                    self.map_epochs.pop(next(iter(self.map_epochs)))
                self.dispatch_ready_pose()

    def on_pose(self, msg):
        if (msg.header.frame_id,msg.child_frame_id)==('stage3_odom','stage3_base_link'):
            self.poses.append(source_ns(msg.header.stamp))

    def on_routed_pose(self, msg):
        stamp=source_ns(msg.header.stamp)
        p=msg.pose.pose.position
        self.routed_poses[stamp]=((msg.header.frame_id,msg.child_frame_id),(p.x,p.y,p.z))
        if self.rolling_flat:
            q=msg.pose.pose.orientation
            v,w=msg.twist.twist.linear,msg.twist.twist.angular
            try:
                rpy=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz').tolist()
                self.routed_motion[stamp]=(tuple(rpy),(v.x,v.y,v.z,w.x,w.y,w.z))
            except ValueError:
                self.routed_motion.pop(stamp,None)
        if len(self.routed_poses)>32:
            oldest=next(iter(self.routed_poses))
            self.routed_poses.pop(oldest)
            self.routed_motion.pop(oldest,None)
        self.dispatch_ready_pose()

    def request(self, now, stamp, msg, alignment):
        status=self.latest_status or {}
        current=status.get('source_ns')
        sample=self.routed_poses.get(current)
        pose=LivePose(current,*sample,status) if sample is not None else None
        if status.get('full_state_valid') is not True:
            reason='latest_svin2_status_not_admitted'
            request=None
        else:
            request,reason=live_request(now,stamp,msg,alignment,self.transform,
                                        self.map_epochs.get(stamp),pose,self.max_map_age_ns)
        if reason and self.last_rejection!=(stamp,reason):
            self.last_rejection=(stamp,reason)
            self.persist(dict(kind='live_map_query_rejected',source_stamp_ns=stamp,
                              query_dispatched_source_ns=now,query_start_pose_source_ns=current,
                              reason=reason,published_commands=False))
        return request

    def result(self, wait=False):
        if self.running is None or (not wait and not self.running.done()):
            return
        try:
            row=self.running.result()
            if self.actual_start and row['clock_map_id']!=(self.latest_status or {}).get('clock_map_id'):
                self.persist(dict(kind='live_map_query_rejected',source_stamp_ns=row['source_stamp_ns'],
                                  reason='estimator_epoch_changed_while_planning',published_commands=False))
            else:
                self.persist(row)
        except (ValueError,OSError,RuntimeError,subprocess.SubprocessError) as error:
            self.persist(dict(kind='live_map_query_failed',source_stamp_ns=self.last_job,error=str(error)))
        finally:
            self.running=None

    def schedule(self):
        if self.flat_planner is not None:
            return
        self.result()
        if self.running is not None:
            return
        start,finish=latest_task(self.pilot)
        if start is None:
            return
        if self.tracking and finish is not None:
            return
        now=self.get_clock().now().nanoseconds
        if finish is not None and now>finish+self.tail_ns:
            return
        eligibility=start+max(0,self.task_ns-TASK_LEAD_NS)
        for stamp,msg in sorted(self.maps,key=lambda ref:ref[0],reverse=True):
            if not (stamp>=eligibility and stamp>=self.last_job+PERIOD_NS
                    and stamp<=now and stamp in self.admitted and stamp in self.poses
                    and (finish is None or stamp<=finish+self.tail_ns)):
                continue
            alignment=stable_alignment(self.transform,stamp)
            if alignment is None:
                continue
            request=self.request(now,stamp,msg,alignment) if self.actual_start else None
            if self.actual_start and request is None:
                break
            self.last_job=stamp
            self.running=self.pool.submit(decode_and_query,self.decoder,msg,alignment,(stamp,now,start,finish),request,self.endpoint_clearance)
            break

    def close(self):
        self.result(wait=True)
        self.pool.shutdown(wait=True,cancel_futures=True)
        if self.tracking:
            self.track_pool.shutdown(wait=True,cancel_futures=True)
        if self.flat_planner is not None:
            self.flat_planner.close()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pilot',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--task-seconds',type=float,required=True)
    parser.add_argument('--observe-demo-tail', action='store_true',
                        help='query through 4 s of the existing 5.25 s passive capture tail')
    parser.add_argument('--start-from-admitted-pose', action='store_true',
                        help='query from the latest exact routed SVIn2 pose, never command tracking')
    parser.add_argument('--live-map-max-age-ms', type=int,
                        help='explicit map freshness budget for the actual-start diagnostic')
    parser.add_argument('--tracking-guidance',action='store_true',help='issue guarded leases after fallback survey')
    parser.add_argument('--replan-on-native-map',action='store_true',
                        help='search from the current estimated pose on each new certified snapshot')
    parser.add_argument('--preview-turn',action='store_true',help='preview an independently cleared adjacent leg')
    parser.add_argument('--dispatch-pose',action='store_true',help='recheck guidance as soon as a fresh pose pair arrives')
    parser.add_argument('--endpoint-clearance',action='store_true',
                        help='check 3D endpoint connectors against the actual blocked voxel boxes')
    parser.add_argument('--flat-nav2',action='store_true',help='track the certified fixed-depth SmacPlanner2D path')
    parser.add_argument('--flat-swept-clearance',action='store_true',
                        help='allow bounded observed steps while building the fixed-depth map')
    parser.add_argument('--flat-known-fixture',action='store_true',
                        help='explicit known-map SVIn2 control demonstration')
    args,ros_args=parser.parse_known_args()
    if not math.isfinite(args.task_seconds) or args.task_seconds<=(0. if args.flat_swept_clearance else 8.):
        parser.error('invalid task or rolling startup hold duration')
    if (args.start_from_admitted_pose != (args.live_map_max_age_ms is not None)
            or (args.live_map_max_age_ms is not None and args.live_map_max_age_ms<=0)):
        parser.error('actual-start query requires an explicit positive --live-map-max-age-ms')
    if args.tracking_guidance and (not args.start_from_admitted_pose or args.live_map_max_age_ms>1500):
        parser.error('tracking requires actual start and at most 1500 ms map age')
    if args.replan_on_native_map and not args.tracking_guidance:
        parser.error('native-map replanning requires tracking')
    if (args.dispatch_pose or args.preview_turn) and not args.endpoint_clearance:
        parser.error('immediate pose dispatch requires 3D endpoint clearance')
    if args.endpoint_clearance and (args.flat_nav2 or not args.tracking_guidance):
        parser.error('endpoint clearance requires 3D tracking')
    if args.flat_nav2 and not args.tracking_guidance:
        parser.error('fixed-depth Nav2 requires tracking')
    if args.flat_swept_clearance and not args.flat_nav2:
        parser.error('swept clearance is limited to the fixed-depth demo')
    if args.flat_known_fixture and not args.flat_swept_clearance:
        parser.error('the known fixture requires the isolated swept-mode demo')
    with args.output.open('x') as output, TemporaryDirectory(prefix='b0-live-3d-decoder-') as loc:
        with args.output.with_suffix('.build.log').open('x') as log:
            decoder=compile_decoder(Path(loc),RUNTIME,log)
        rclpy.init(args=ros_args)
        node=Observer(args,decoder,output)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt,ExternalShutdownException):
            pass
        except rclpy_implementation.RCLError:
            # Humble may invalidate the context while spin is creating its wait set.
            if rclpy.ok():
                raise
        finally:
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    main()
