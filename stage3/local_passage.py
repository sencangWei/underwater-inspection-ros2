"""B0 simulation only. Plan in sweep_shadow, guard short horizontal commands."""
from collections import deque
import json
import math
from pathlib import Path
import sys
import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter
from risk_route import plan
from pillar_corner_ranges import TOPICS, MIN_M, MAX_M

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'stage4'))
from rolling_motion import MAX_SPEED_MPS, SPEED_MPS, STEP_M, stopping_m, world_xy

DURATION = 12
MAP_NS = 1_500_000_000
CORNER_NS = 250_000_000


def forward_window(grid, start, direction=(1,0)):
    """Fixed-depth cardinal translation in sweep_shadow. Never write clearance into the map."""
    # Bound a 10 cm command, braking at maximum admitted speed and 3.5 cm
    # of displacement since the snapshot. Keep margin around the whole hull
    # for obstacle vetoes. Require free evidence from the bow outwards.
    reach = STEP_M + stopping_m(MAX_SPEED_MPS)
    lower = np.array([-.46, -.52, -.42])
    upper = np.array([.46, .52, .32])
    axis = 0 if direction[0] else 1
    sign = direction[axis]
    if sign>0:
        upper[axis] += reach
    else:
        lower[axis] -= reach
    step = float(grid['resolution'])
    origin = grid['origin'] - np.asarray(start)
    lo = np.floor((lower-origin)/step).astype(int)
    hi = np.floor((upper-origin)/step).astype(int)+1
    if np.any(lo<0) or np.any(hi>grid['state'].shape):
        return dict(reason='WINDOW_EDGE')
    box = tuple(map(slice,lo,hi))
    state = grid['state'][box]
    suspect = grid['measured'][box] & (grid['log_odds'][box]>=math.log(.85/.15))
    blocked = int(np.count_nonzero((state==1)|suspect))
    edges = origin[axis]+(np.arange(lo[axis],hi[axis])+(sign>0))*step
    front = np.moveaxis(state,axis,0)[sign*edges > .16]
    unknown = int(np.count_nonzero(front!=0))
    reason = 'OBSTACLE' if blocked else 'FRONT_UNKNOWN' if unknown else 'CLEAR'
    return dict(reason=reason, blocked=blocked, front_cells=int(front.size),
                front_free=int(front.size-unknown), reach_m=float(max(upper[axis],-lower[axis])))


DIRECTIONS = ((1,0),(0,1),(0,-1),(-1,0))


def horizontal_options(grid, start, goal):
    """Rank cardinal steps by distance to goal around obstacles at held depth.

    The cost-to-go may cross unknown water. Only a separately checked
    directional stopping window can authorize the next command.
    """
    step=float(grid['resolution'])
    a,b=np.floor((np.asarray([start,goal])-grid['origin'])/step).astype(int)
    z=slice(max(0,a[2]-math.ceil(.42/step)),a[2]+math.ceil(.32/step)+1)
    occupied=(grid['state'][:,:,z]==1) | (grid['measured'][:,:,z] &
                                         (grid['log_odds'][:,:,z]>=math.log(.85/.15)))
    size=tuple(2*math.ceil(v/step)+1 for v in (.46,.52))
    blocked=maximum_filter(occupied.any(axis=2),size=size,mode='constant',cval=1)
    dist=np.full(blocked.shape,np.inf)
    target=tuple(b[:2])
    queue=deque()
    if not blocked[target]:
        dist[target]=0
        queue.append(target)
    while queue:
        x,y=queue.popleft()
        for dx,dy in DIRECTIONS:
            q=x+dx,y+dy
            if not blocked[q] and dist[q]==np.inf:
                dist[q]=dist[x,y]+1
                queue.append(q)
    options=[]
    for d in DIRECTIONS:
        window=forward_window(grid,start,d)
        if d==(1,0):
            forward=window
        if window['reason']!='CLEAR':
            continue
        q=tuple(a[:2]+d)
        score=dist[q]
        if not math.isfinite(score):
            # No complete route: only explore towards the goal.
            if np.dot(d,np.asarray(goal)[:2]-start[:2])<=0:
                continue
            score=dist.size
        options.append((float(score),d))
    options.sort(key=lambda item:item[0])
    return forward,[list(d) for _,d in options]


def choose_step(proposal,corners,speed):
    """Reject approaches to nearby corner echoes. +Y is port in sweep_shadow."""
    warning=.49+stopping_m(max(SPEED_MPS,speed))+3*STEP_M
    for dx,dy in proposal['steps']:
        if (dx,dy) not in DIRECTIONS:
            raise ValueError('invalid local step')
        for key in TOPICS:
            r=corners[key][1]
            if r is None or r>warning:
                continue
            if dx*(1 if key.startswith('front') else -1)>0 or dy*(1 if key.endswith('port') else -1)>0:
                break
        else:
            return np.array([dx,-dy])*STEP_M
    return None


def propose(grid, start, goal):
    start=np.asarray(start,float)
    result, layers=plan(grid,start,goal)
    state,_,_,_,hard,a,_b,_path=layers
    step=float(grid['resolution'])
    # EDT on the cropped query box, blocking unknowns and exterior. Account
    # for both the occupied voxel extent and the off-centre starting position.
    edt=distance_transform_edt(np.pad((state==0)&~hard,1),sampling=step)
    radius=float(edt[tuple(np.array(a)+1)]-math.sqrt(3)*step/2
                 -np.linalg.norm(start-result['endpoints'][0]))
    forward,steps=horizontal_options(grid,start,goal)
    result.update(epoch=str(grid['epoch']),start=start.tolist(),goal=list(map(float,goal)),
                  clearance_m=radius, frame='sweep_shadow', forward=forward, steps=steps)
    return result


def scan_window(grid, body, side, *, navigation=False):
    """B0 rotation only. Track observed hit vetoes separately from unknown space."""
    rel=grid['origin']-body
    step=float(grid['resolution'])
    state=grid['state']
    axes=[o+(np.arange(n)+.5)*step for o,n in zip(rel,state.shape)]
    # Include the complete voxel at the circumscribed horizontal radius.
    x,y,z=axes
    disk=np.hypot(x[:,None],y[None,:]) <= np.hypot(.46,.52)+step/np.sqrt(2)+.04
    slab=(z>=-.42-step/2)&(z<=.32+step/2)
    mask=disk[:,:,None]&slab
    suspect=grid['measured'] & (grid['log_odds']>=np.log(.85/.15))
    blocked=int(np.count_nonzero(mask & ((state==1)|suspect)))
    # Fixed world sector for before/after comparison, independent of vehicle yaw.
    lateral=y if side=='port' else -y
    sector=(abs(x[:,None])<=.5)&(lateral[None,:]>.16)&(lateral[None,:]<=2.)
    band=state[sector][:,slab]
    result=dict(side=side,blocked=blocked,total=int(band.size),free=int((band==0).sum()),
                occupied=int((band==1).sum()),free_columns=int((band==0).all(1).sum()))
    if navigation:
        evidence=grid['navigation_odds'][sector][:,slab]<0
        result['navigation_only']=int(evidence.sum())
        result['near_navigation_only']=int((grid['navigation_odds'][sector & (lateral[None,:]<=.6)][:,slab]<0).sum())
    return result


def gate(proposal, now, epoch, position, speed, corners, *, yaw=None, scan_side=None):
    if not proposal:
        return 'NO_MAP'
    if not epoch or proposal.get('epoch')!=epoch or proposal.get('frame')!='sweep_shadow':
        return 'FRAME_OR_EPOCH'
    if not 0<=now-proposal['stamp']<=MAP_NS:
        return 'MAP_AGE'
    if not 0<=now-proposal.get('stereo_stamp',proposal['stamp'])<=MAP_NS:
        return 'STEREO_AGE'
    if 'flow_stamp' in proposal and (not proposal['flow_stamp']
            or not 0<=now-proposal['flow_stamp']<=1_250_000_000):
        return 'DWB_FLOW_STALE'
    if not np.isfinite(speed) or speed<0 or speed>MAX_SPEED_MPS:
        return 'SPEED'
    offset=float(np.linalg.norm(np.asarray(position)-proposal['start']))
    if not np.isfinite(offset) or offset>.10:
        return 'START_MOVED'
    stop=stopping_m(max(SPEED_MPS,speed))
    for key in TOPICS:
        if key not in corners:
            return 'CORNER_MISSING'
        stamp,r=corners[key]
        if not 0<=now-stamp<=CORNER_NS:
            return 'CORNER_AGE'
        # A missing echo is not positive evidence. No corner ever clears a cell.
        if r is not None and (not MIN_M<=r<MAX_M or r<=stop+.15+.34):
            return 'CORNER_BRAKE'
    if scan_side is not None:
        window=proposal.get('scan',{})
        if window.get('side')!=scan_side or window.get('blocked')!=0 or offset>.035:
            return 'SCAN_BLOCKED'
        if yaw is None or not math.isfinite(yaw) or abs(yaw)>1.65:
            return 'SCAN_AXIS'
        return 'SCAN'
    if yaw is not None:
        remaining = np.asarray(proposal['goal'])-position
        if 'face_error' in proposal:
            remaining[0]=proposal['face_error']
        if not np.isfinite(remaining).all() or not math.isfinite(yaw):
            return 'INVALID_POSE'
        arrived=np.linalg.norm(remaining)<.075
        if arrived and 'dwb' not in proposal:
            return 'AT_GOAL'
        if offset>.035:
            return 'START_MOVED'
        if abs(yaw)>.05 or abs(remaining[2])>.05:
            return 'OFF_AXIS'
        if 'dwb' in proposal:
            dwb=proposal['dwb']
            if dwb.get('probe') and now>=dwb['expires']:
                return 'PROBE_EXPIRED'
            hold=dwb['status']=='HOLD' and dwb.get('known_launch') is True
            if hold and not arrived:
                return 'HOLD_MOVED'
            if not hold and dwb['status']!='OK':
                return 'DWB_'+dwb['status']
            if not 0<=now-dwb['tick']<=500_000_000 or now-proposal['stamp']>500_000_000:
                return 'DWB_AGE'
            if not np.linalg.norm(np.asarray(position)-dwb['pos'])<=.035:
                return 'START_MOVED'
            v=np.asarray(dwb['v_ne'])
            if v.shape!=(2,) or not np.linalg.norm(v)<=(.018001 if hold else .050001):
                return 'DWB_INVALID'
            if not 0<dwb['cap']<=SPEED_MPS or speed>dwb['cap']:
                return 'DWB_CLEARANCE'
            # Corner transducers are fixed in the forward/starboard body frame.
            body_v=world_xy(-yaw,v)
            for key in TOPICS:
                r=corners[key][1]
                if r is not None and r<=.49+stop+3*STEP_M:
                    if (body_v[0]*(1 if key.startswith('front') else -1)>0 or
                            body_v[1]*(-1 if key.endswith('port') else 1)>0):
                        return 'CORNER_BLOCKED'
            if hold:
                if v@(remaining[:2]*[1,-1])<0:
                    return 'HOLD_MOVED'
                return 'AT_GOAL'
            if 'flow_stamp' in proposal and dwb.get('probe'):
                # Leave 2 cm for estimation uncertainty inside the 7.5 cm test.
                if np.linalg.norm(remaining)<.055:
                    return 'AT_GOAL' if speed<.005 else 'BRAKE'
                arrived=False
            if arrived or not np.linalg.norm(v):
                return 'BRAKE'
            return 'GO'
        if choose_step(proposal,corners,speed) is not None:
            return 'GO'
        if proposal['steps']:
            return 'CORNER_BLOCKED'
        reason=proposal['forward']['reason']
        return reason if reason in ('OBSTACLE','FRONT_UNKNOWN','WINDOW_EDGE') else 'NO_LOCAL_STEP'
    if not proposal['path']:
        return 'NO_ROUTE'
    radius=proposal['clearance_m']
    if not math.isfinite(radius) or radius-offset<=.49+stop:
        return 'STOPPING_VOLUME'
    if not proposal['strict_path']:
        return 'UNCERTIFIED_ROUTE'
    if len(proposal['path'])<2 or np.linalg.norm(np.asarray(position)-proposal['goal'])<.075:
        return 'AT_GOAL'
    if abs(proposal['path'][1][2]-proposal['path'][0][2])>.001:
        return 'VERTICAL_STEP'
    return 'GO'


def local_grid(volume, body, goal, *, frame='sweep_shadow'):
    """Crop before convolution. Five extra voxels cover all stencil dependencies."""
    import copy
    step=.1
    ijk=np.floor((np.asarray([body,goal])-volume.origin)/step).astype(int)
    lo=np.maximum(ijk.min(axis=0)-26,0)
    hi=np.minimum(ijk.max(axis=0)+27,volume.shape)
    box=tuple(map(slice,lo,hi))
    tile=copy.copy(volume)
    tile.shape=tuple(hi-lo)
    tile.origin=volume.origin+lo*step
    for name in ('odds','repeated','dense','sonar','hit_count','near','sources',
                 'passage','weak_hits','pending_weak','weak_streak','weak_rays','weak_repeat','weak_near'):
        setattr(tile,name,getattr(volume,name).reshape(volume.shape)[box].ravel())
    state=tile.snapshot(navigation=True)
    def shaped(x):
        return x.reshape(tile.shape)
    return dict(state=state,origin=tile.origin,resolution=step,stamp=volume.last[0],epoch=tile.epoch,
                frame=frame,log_odds=shaped(tile.odds)*.45,
                measured=shaped((tile.hit_count>0)|(tile.sources>0)),
                hit_count=shaped(tile.hit_count),dense_frames=shaped(tile.dense),near_votes=shaped(tile.near),independent_view=shaped(tile.repeated),raw_sonar=shaped(tile.sonar),
                weak_rays=shaped(tile.weak_rays),weak_hits=shaped(tile.weak_hits),
                pending_weak=shaped(tile.pending_weak),soft_conflict=shaped(tile.soft_conflicts()),
                candidate_free=shaped(tile.candidate_free),navigation_odds=shaped(tile.navigation_odds))


def stream(run):
    from probability_map import ProbabilityMap
    from probability_stream import events, integrate
    from stereo_rig import read_stereo_rig
    import xml.etree.ElementTree as ET
    scene=run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ET.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    marker=run/'config_snapshot/b0_scan_side'
    scan_side=marker.read_text() if marker.exists() else None
    post_turn=(run/'config_snapshot/b0_scan_probe').is_file()
    volume=ProbabilityMap()
    tracker=None
    if (run/'config_snapshot/b0_face_track').is_file():
        from dwb_shadow.face_track import FaceTrack
        verify_gap=all((run/'config_snapshot'/name).is_file() for name in
                       ('b0_face_flow','b0_velocity_bias','b0_renew_probe','b0_rolling_probe'))
        tracker=FaceTrack(verify_gap=verify_gap)
    probe=None
    binary=run/'config_snapshot/dwb_probe'
    if binary.is_file():
        from dwb_shadow.live import LiveProbe
        probe=LiveProbe(run,binary)
    last=0
    goal=None
    renew=(run/'config_snapshot/b0_renew_probe').is_file()
    flow=None
    flow_y=flow_distance=None
    if (run/'config_snapshot/b0_face_flow').is_file():
        import cv2
        from dwb_shadow.face_flow import FaceFlow
        cv2.setNumThreads(1)
        flow=FaceFlow()
    plan_ns=100_000_000 if renew else 250_000_000
    with (run/'local_plans.jsonl').open('x',buffering=1) as log:
        for event in events(run,True,include_body=True,live_pillar=True):
            frame_shift=event[3]
            if tracker:
                event=tracker.correct(event)
            if flow:
                tick,channel,path,shift,body=event
                if channel:
                    with np.load(path,allow_pickle=False) as packet:
                        flow.update(packet,tick,tracker)
                        tracker.observe_stereo(packet,tick,flow)
                        if flow.last==tick:
                            flow_y=float(packet['body_xyz'][1]+flow.dy)
                            flow_distance=tracker.last[2]
                dy=np.array([0.,flow.dy,0.])
                event=tick,channel,path,shift+dy,None if body is None else body+dy
            if tracker and not tracker.map_ready(event[0]):
                # Do not integrate an unverified shift or refresh the last plan.
                continue
            integrate(volume,event,fb)
            if event[1]:
                stereo_stamp=event[0]
                if scan_side:
                    from dwb_shadow.live import stereo_sections, visible_sectors
                    with np.load(event[2],allow_pickle=False) as packet:
                        surface=stereo_sections(packet,baseline,fb,event[3])
                        navigation=stereo_sections(packet,baseline,fb,event[3],navigation=True)
                if probe and probe.explore:
                    from dwb_shadow.live import stereo_sections
                    with np.load(event[2],allow_pickle=False) as packet:
                        probe.segments=stereo_sections(packet,baseline,fb,event[3])
            tick,channel,_,shift,body=event
            if channel or body is None or tick-last<plan_ns or not volume.stats['stereo_frames']:
                continue
            if goal is None:
                goal=np.asarray(body)-frame_shift+[.5,0.,0.]
            grid=local_grid(volume,body,goal+frame_shift)
            row=propose(grid,body,goal+frame_shift)
            row.update(stereo_stamp=stereo_stamp,shift=shift.tolist(),fls=volume.stats['fls_frames'],stereo=volume.stats['stereo_frames'])
            if scan_side:
                row['scan']=scan_window(grid,body,scan_side,navigation=True)
                # The sonar arm points forward. Query the current heading only.
                with np.load(event[2],allow_pickle=False) as packet:
                    arm=packet['center']+shift-body
                yaw=np.arctan2(arm[1],arm[0])
                c,s=np.cos(yaw),np.sin(yaw)
                rot=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
                row['scan_yaw']=float(yaw)
                if post_turn:
                    from dwb_shadow.scan_probe import evidence
                    row['probe_evidence']=evidence(grid,body,yaw)
                for name,lines in [('surface',surface),('navigation',navigation)]:
                    local=[((a-body)@rot,(b-body)@rot) for a,b in lines]
                    row[name+'_sectors']=visible_sectors(local,np.zeros(3)).tolist()
            if tracker:
                row.update(frame_shift=frame_shift.tolist(),face_dx=tracker.offset,
                           face_distance=tracker.last[2] if tracker.last else None,
                           face_lost=tracker.lost,face_restarts=tracker.restarts,face_rate=tracker.rate)
            if flow:
                confirmed=flow.confirmed==(row['epoch'],tracker.restarts)
                row.update(flow_y=flow_y,flow_distance=flow_distance,flow_dy=flow.dy,
                           flow_support=flow.support,flow_stamp=flow.last if confirmed else None,
                           flow_confirmed=confirmed)
            if flow and (not confirmed or not flow.last or tick-flow.last>1_250_000_000):
                row['dwb']=dict(status='FLOW_STALE')
            elif tracker and tracker.lost:
                row['dwb']=dict(status='PROFILE_LOST')
            elif probe:
                row['dwb']=probe.query(grid,row)
            data=json.dumps(row,allow_nan=False)
            tmp=run/'local_plan.tmp'
            tmp.write_text(data)
            tmp.replace(run/'local_plan.json')
            print(data,file=log)
            last=tick


if __name__=='__main__':
    stream(Path(sys.argv[1]))
