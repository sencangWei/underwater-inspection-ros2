"""Compare old endpoint and rolling sweep gates on sealed, estimate-only B0 data."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import asdict
from functools import partial
import json
from math import ceil, cos, floor, hypot, sin
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from nav_msgs.msg import Odometry
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from audit_flat_avoidance import rows, seal
from flat_nav2 import slab_cells
from flat_survey_reference import FLAT_GOAL_NE
from local_mapping_odom import source_ns
from probe_live_bay_3d import (MAP, PRIVATE_TF, ROUTED_ODOM, STATUS, decode_volume,
                               flat_goal_from_task, flat_plane_margin, live_request,
                               native_identity, stable_alignment)
from project_guarded_native_b0 import RUNTIME, compile_decoder, open_bag_part
from rolling_flat import RollingFlat
from rolling_motion import STEP_M, admissible_motion
from run_native_3d_plan import CLEARANCE_M, FLIP
from online_plan_handoff import LivePose
from volume_planner import FixedDepthSpace, UNKNOWN


NS = 1_000_000_000
TOPICS = {MAP:Octomap, PRIVATE_TF:TFMessage, ROUTED_ODOM:Odometry, STATUS:String, '/clock':Clock}


def load_inputs(parts, keep_map):
    maps, map_order, transforms, routed, clocks = {}, [], {}, {}, []
    status = defaultdict(list)
    duplicates = set()
    for part in parts:
        with open_bag_part(part) as db:
            sql = ('SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id '
                   'WHERE t.name IN (?,?,?,?,?) ORDER BY m.timestamp,m.id')
            for name, when, raw in db.execute(sql,tuple(TOPICS)):
                msg = deserialize_message(raw,TOPICS[name])
                if name==MAP:
                    if (identity := native_identity(msg)) is None:
                        continue
                    stamp,digest,_ = identity
                    map_order.append((when,stamp))
                    if keep_map(stamp):
                        if stamp in maps and maps[stamp][2]!=digest:
                            duplicates.add(stamp)
                        else:
                            maps.setdefault(stamp,(when,msg,digest))
                elif name==ROUTED_ODOM:
                    p,q = msg.pose.pose.position,msg.pose.pose.orientation
                    v,w = msg.twist.twist.linear,msg.twist.twist.angular
                    if (msg.header.frame_id,msg.child_frame_id)!=('local_ned','bluerov2/base_link'):
                        continue
                    try:
                        rpy = tuple(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz'))
                    except ValueError:
                        continue
                    t = source_ns(msg.header.stamp)
                    routed.setdefault(t,(when,(p.x,p.y,p.z),rpy,(v.x,v.y,v.z,w.x,w.y,w.z)))
                elif name==STATUS:
                    state = json.loads(msg.data)
                    t = state.get('source_ns')
                    if type(t) is int and t>0:
                        status[t].append((when,state))
                elif name==PRIVATE_TF:
                    for item in msg.transforms:
                        if (item.header.frame_id,item.child_frame_id)==('stage3_map','stage3_odom'):
                            q,p = item.transform.rotation,item.transform.translation
                            transforms[source_ns(item.header.stamp)] = (
                                Rotation.from_quat([q.x,q.y,q.z,q.w]),np.array([p.x,p.y,p.z]))
                else:
                    clocks.append((when,source_ns(msg.clock)))
    return maps,duplicates,map_order,transforms,routed,status,clocks


def candidate_inputs(stamp, entry, old_dispatch, transforms, routed, status, clock_at,
                     next_map_time, early_start):
    alignment = stable_alignment(transforms,stamp)
    if alignment is None:
        return None,'unbracketed_map_tf'
    map_when, msg, _ = entry
    maps_states = {s.get('clock_map_id') for _,s in status[stamp]
                   if s.get('horizontal_valid') is True and s.get('source_ns')==stamp}
    if len(maps_states)!=1:
        return None,'ambiguous_map_epoch'
    epoch, = maps_states
    if old_dispatch:
        ticks = (old_dispatch['pose_source_ns'],)
    else:
        ticks = sorted(t for t in routed if stamp<=t<=stamp+1_500_000_000)
    rejection = 'exact_routed_pose_missing'
    for tick in ticks:
        if tick not in routed:
            continue
        pose_when,pos,attitude,vel = routed[tick]
        if old_dispatch and not np.allclose(pos,old_dispatch['start_ned_m'],atol=1e-12,rtol=0.):
            return None,'logged_exact_pose_mismatch'
        for state_when,state in status[tick]:
            if old_dispatch:
                now = old_dispatch['source_ns']
                if type(state.get('source_clock_ns')) is not int or state['source_clock_ns']>now:
                    continue
            else:
                available = max(map_when,pose_when,state_when)
                if available>=next_map_time:
                    continue
                now = clock_at(available)
                if now<early_start:
                    continue
            pose = LivePose(tick,('local_ned','bluerov2/base_link'),pos,state)
            request,reason = live_request(now,stamp,msg,alignment,transforms,epoch,pose,1_500_000_000)
            if request is not None:
                return (alignment,pos,attitude,vel,tick,now),None
            rejection = reason
    return None,rejection


def first_straight_blockers(rolling, volume, pos, attitude, vel, goal, map_depth, half_height):
    """Expose exact predicate columns and their raw 3D unknown members."""
    if not admissible_motion(attitude,vel):
        return None
    ahead = np.asarray(goal[:2])-pos[:2]
    gap = hypot(*ahead)
    if gap<.065:
        return None
    checker = rolling.swept
    original = checker.check
    checker.check = partial(original,details=True)
    try:
        result = rolling.motion_result(pos,attitude,vel,ahead/gap,min(STEP_M,gap))
    finally:
        del checker.check
    if result.allowed or result.cells is None or not result.new_unknown_cells:
        return None

    # Horizontal coordinates use the reported yaw for intuitive forward/right
    # relative to base, not a prediction of what the optical image can see.
    yaw = attitude[2]
    c,s = cos(yaw),sin(yaw)
    body_yaw_axes = np.array(((c,-s),(s,c)))
    full_body = Rotation.from_euler('xyz',attitude).inv()
    local_origin = np.asarray(rolling.local((0.,0.,0.)))
    native_axes_local = np.asarray([rolling.local(axis) for axis in np.eye(3)])-local_origin
    body_from_native_ned = full_body.apply(native_axes_local).T
    origin = np.asarray(volume.origin)
    step = volume.step
    xy_shift = np.rint((checker.origin-origin[:2])/step).astype(int)
    scaled = [(depth-origin[2])/step for depth in (map_depth-half_height,map_depth+half_height)]
    scaled = [round(x) if abs(x-round(x))<1e-9 else x for x in scaled]
    slab_z = (floor(scaled[0]),ceil(scaled[1]))
    native_shape = np.asarray(volume.voxels.shape)

    def describe(keys, raw_unknown=False):
        entries, voxels = [], []
        for i,j in keys:
            ne = checker.origin+step*(np.array([i,j])+.5)
            rel = np.asarray(rolling.local((*ne,map_depth)))-pos
            fr = rel[:2]@body_yaw_axes
            ij = np.array([i,j])+xy_shift
            inside_xy = bool(np.all((ij>=0)&(ij<native_shape[:2])))
            entry = dict(swept_grid_index_ne=[i,j],native_grid_index_ne=ij.tolist() if inside_xy else None,
                         forward_right_m=fr.tolist())
            if raw_unknown:
                in_bounds = range(max(0,slab_z[0]),min(native_shape[2],slab_z[1])) if inside_xy else ()
                raw = []
                for k in in_bounds:
                    if volume.voxels[(*ij,k)]!=UNKNOWN:
                        continue
                    d = origin[2]+step*(k+.5)
                    r = np.asarray(rolling.local((*ne,d)))-pos
                    frd = full_body.apply(r).tolist()
                    raw.append(dict(depth_index=k,body_frd_m=frd,native_map_ned_m=[*ne,d]))
                    voxels.append(frd)
                entry.update(raw_unknown_voxels=raw,
                             outside_native_slab_layers=slab_z[1]-slab_z[0]-len(in_bounds))
            entries.append(entry)
        points = np.asarray([e['forward_right_m'] for e in entries])
        group = dict(cells=entries,center_bounds_forward_right_m=[points.min(axis=0).tolist(),
                      points.max(axis=0).tolist()] if len(points) else None)
        if raw_unknown:
            xyz = np.asarray(voxels)
            group.update(native_unknown_voxels=len(xyz),
                         center_bounds_native_unknown_body_frd_m=[xyz.min(axis=0).tolist(),
                             xyz.max(axis=0).tolist()] if len(xyz) else None,
                         columns_with_outside_native_layers=sum(e['outside_native_slab_layers']>0 for e in entries))
        return group

    return dict(straight_command_local_ne_unit=(ahead/gap).tolist(),requested_step_m=min(STEP_M,gap),
                result=result.reason,native_cell_step_m=step,
                estimate_body_rpy_rad=attitude,body_from_native_ned_rotation=body_from_native_ned.tolist(),
                depth_slab_map_ned_m=[map_depth-half_height,map_depth+half_height],
                new_unknown=describe(result.cells.new_unknown,True),
                initial_only_unknown=describe(result.cells.initial_only_unknown),
                occupied=describe(result.cells.occupied),
                scope='Closed-cell sweep on depth projection; reported positions are cell centers. '
                      'One unobserved depth layer can make a full 2D column unknown. '
                      'Within-map native unknown voxels are distinguished from out-of-grid padding. '
                      'Neither this map nor a pose-center plot proves camera visibility.')


def score(decoder, msg, alignment, pos, attitude, vel, goal, depths, *, blockers=False):
    rotation, translation, _ = alignment
    world = lambda p: FLIP*(rotation.apply(FLIP*np.asarray(p))+translation)
    local = lambda p: tuple(FLIP*rotation.inv().apply(FLIP*np.asarray(p)-translation))
    normal = FLIP*rotation.apply((0.,0.,1.))
    if normal[2]>-.95:
        return {'not_scored':'nonhorizontal_map_alignment'}
    volume = decode_volume(decoder,msg,binary=True)
    old_depth,new_depth = depths
    start = world((*pos[:2],old_depth))
    end = world((*goal,old_depth))
    end[2] = start[2]
    _,old_half = flat_plane_margin(volume,start,normal,.40)
    old_slab = slab_cells(volume,float(start[2]),old_half)
    old = FixedDepthSpace(volume,old_slab,CLEARANCE_M)
    old_start,old_goal = old.contains(start),old.contains(end)
    roll_start = world((*pos[:2],new_depth))
    _,new_half = flat_plane_margin(volume,roll_start,normal,.43)
    new_slab = slab_cells(volume,float(roll_start[2]),new_half)
    rolling = RollingFlat(volume,new_slab,world,local,new_depth)
    if abs(pos[2]-new_depth)>.10:
        target,reason,check = None,'fixed_depth_estimate_deviation',None
    else:
        target,reason,check = rolling.step(pos,attitude,vel,(*goal,new_depth))
    answer = dict(old_start=old_start,old_goal=old_goal,old_endpoint_gate=old_start and old_goal,
                rolling_step=target is not None,rolling_reason=reason,
                rolling_target=target,sweep=asdict(check) if check else None,
                old_body_depth_m=old_depth,rolling_body_depth_m=new_depth,
                old_projected_half_height_m=old_half,rolling_projected_half_height_m=new_half,
                old_free_cells=int(np.count_nonzero(old_slab==0)),
                rolling_free_cells=int(np.count_nonzero(new_slab==0)))
    if blockers and abs(pos[2]-new_depth)<=.10:
        details = first_straight_blockers(rolling,volume,pos,attitude,vel,goal,float(roll_start[2]),new_half)
        if details is not None:
            answer['first_straight_blockers'] = details
    return answer


def audit(run, decoder, early_s, handoff_s, *, blocker_limit=0):
    _,parts = seal(run)
    events = {r['event']:r for r in rows(run/'pilot.jsonl') if r.get('feedback_source')=='svin2'}
    start,finish = (events[k]['source_ns'] for k in ('task_started','task_finished'))
    goal = flat_goal_from_task(run/'pilot.jsonl',start,FLAT_GOAL_NE)
    if goal is None:
        raise ValueError('cannot resolve the fixed mission goal in admitted estimate coordinates')
    early_start = start+round(early_s[0]*NS)
    early_stop = start+round(early_s[1]*NS)
    old_end = finish+round(handoff_s*NS)
    tracking = rows(run/'live_3d_actual_start.jsonl')
    dispatch = {r['source_stamp_ns']:r for r in tracking if r.get('kind')=='tracking_job_dispatched'
                and finish<=r['source_ns']<=old_end}
    old_logs = {r['source_stamp_ns']:r for r in tracking if r.get('kind')=='tracking_job_completed'
                and r['source_stamp_ns'] in dispatch}
    live_wait = {}
    for r in tracking:
        if (r.get('kind')=='tracking_waiting' and r.get('reason')=='unknown_new'
                and r['source_stamp_ns'] in dispatch):
            live_wait.setdefault(r['source_stamp_ns'],r)
    maps,duplicates,map_order,transforms,routed,status,clocks = load_inputs(
        parts,lambda st: early_start-1_500_000_000<=st<=early_stop or st in dispatch)
    clock_times = [w for w,_ in clocks]
    def clock_at(when):
        return clocks[max(0,bisect_left(clock_times,when+1)-1)][1]

    next_maps = {a[1]:b[0] for a,b in zip(map_order,map_order[1:]) if a[1]!=b[1]}
    depth,lines,details_recorded = {},defaultdict(list),Counter()
    for stamp,entry in sorted(maps.items()):
        phase = 'old_handoff' if stamp in dispatch else 'early_rolling'
        result = dict(source_ns=stamp,map_task_s=(stamp-start)/NS,map_payload_sha256=entry[2])
        lines[phase].append(result)
        if stamp in duplicates:
            result['not_scored']='conflicting_same_stamp_maps'
            continue
        pair,reason = candidate_inputs(stamp,entry,dispatch.get(stamp),transforms,routed,status,clock_at,
                                       next_maps.get(stamp,2**63-1),early_start)
        if pair is None:
            result['not_scored']=reason
            continue
        alignment,pos,attitude,vel,pose_tick,now = pair
        if phase=='early_rolling' and now>early_stop:
            result['not_scored']='outside_early_wall_aligned_source_window'
            continue
        result.update(pose_source_ns=pose_tick,decision_source_ns=now,decision_task_s=(now-start)/NS,
                      position_ned_m=pos,heading_rad=attitude[2],speed_mps=hypot(*vel[:2]),tf_bracket_ns=alignment[2])
        chosen_depth = depth.setdefault(phase,pos[2])
        result.update(score(decoder,entry[1],alignment,pos,attitude,vel,goal,(chosen_depth,chosen_depth),
                            blockers=details_recorded[phase]<blocker_limit))
        if 'first_straight_blockers' in result:
            details_recorded[phase]+=1
        if stamp in old_logs:
            log = old_logs[stamp]
            if 'start_certified' in log:
                result['old_gate_agrees_with_recording'] = (result.get('old_start') is log.get('start_certified')
                                                            and result.get('old_goal') is log.get('goal_certified'))
            if log.get('result')=='swept_map_ready':
                result['recorded_swept_map_ready_source_ns']=log['source_ns']
                result['compared_pose_is_logged_dispatch_not_implied_waiting_pose']=True
                if stamp in live_wait:
                    event = live_wait[stamp]
                    result['recorded_live_waiting_source_ns']=event['source_ns']
                    result['recorded_live_waiting_new_unknown_cells']=event['new_unknown_cells']
    phases = {}
    for phase in ('early_rolling','old_handoff'):
        records = lines[phase]
        valid = [r for r in records if 'rolling_step' in r]
        phases[phase] = dict(considered=len(records), scored=len(valid),
                             old_endpoint_gate_pass=sum(r['old_endpoint_gate'] for r in valid),
                             rolling_step_pass=sum(r['rolling_step'] for r in valid),
                             same_input_old_stop_rolling_step=sum(not r['old_endpoint_gate'] and r['rolling_step'] for r in valid),
                             old_gate_recording_mismatches=sum(r.get('old_gate_agrees_with_recording') is False for r in valid),
                             rolling_reasons=dict(Counter(r['rolling_reason'] for r in valid)),
                             skipped=dict(Counter(r['not_scored'] for r in records if 'not_scored' in r)),records=records)
    return dict(run=run.name,goal_local_NE_m=goal,early_source_task_range_s=early_s,
                handoff_logged_dispatch_range_s=[0.,handoff_s],phases=phases,
                scope='sealed estimate-only snapshots. Early pairs use first recorder-observed admitted source/pose after map. '
                      'Handoff uses original exact navigation dispatch poses. No Nav2 request, truth or propulsion. '
                      'Candidate acceptance cannot predict the next map, trajectory or mission completion.')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    cli.add_argument('--early-s',nargs=2,type=float,default=(1.2,10.))
    cli.add_argument('--handoff-s',type=float,default=10.)
    cli.add_argument('--first-blockers',type=int,nargs='?',const=1,default=0,
                     help='include directional coordinates and raw 3D data for the first N blocked steps per phase')
    cli.add_argument('--out',type=Path)
    args = cli.parse_args()
    if not (0.<=args.early_s[0]<args.early_s[1]<=30. and 0.<args.handoff_s<=65. and 0<=args.first_blockers<=10):
        cli.error('expected an early source window within 0–30 s and handoff sample duration in 0–65 s')
    with TemporaryDirectory(prefix='rolling-flat-audit-') as folder:
        path = Path(folder)
        with (path/'build.log').open('x') as log:
            decoder = compile_decoder(path,RUNTIME,log)
        result = audit(args.run,decoder,args.early_s,args.handoff_s,blocker_limit=args.first_blockers)
    encoded = json.dumps(result,indent=2,allow_nan=False)+'\n'
    if args.out:
        with args.out.open('x') as file:
            file.write(encoded)
    else:
        print(encoded,end='')


if __name__=='__main__':
    main()
