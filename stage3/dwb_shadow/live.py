"""B0 only. Run the native DWB process outside the pilot control callback."""
import json
import os
from pathlib import Path
import select
import subprocess
import numpy as np

from .replay import window
from .face_track import face_range
from rolling_motion import SPEED_MPS, MAX_SPEED_MPS, stopping_m, world_xy


def terminal_velocity(raw, error, launch):
    """Use metric target only in the declared empty launch test, after DWB accepts."""
    distance=np.linalg.norm(error)
    if launch is None or distance>.25 or raw@error<=0:
        return raw
    return error*min(.45,SPEED_MPS/distance)


def hold_velocity(error):
    """Gentle position return in the declared B0 launch box, 2 cm deadband."""
    distance=np.linalg.norm(error)
    if distance<=.02:
        return np.zeros(2)
    return error*(min(.018,.4*(distance-.02))/distance)


def speed_limit(grid, start, direction, drift, launch=None, *, yaw=0., diagnostics=None):
    """Test progressively shorter braking envelopes against the original 3D map."""
    if launch is None:
        from .near_field import translation_limit
        return translation_limit(grid,start,direction,drift,yaw,diagnostics)
    for limit in (SPEED_MPS, .04, .03, .02, .01):
        if np.linalg.norm(drift)>limit+1e-6:
            continue
        # One map refresh plus the existing reaction and braking model.
        distance=.25*limit+stopping_m(limit)
        lower=np.array([-.46,-.52,-.42])
        upper=np.array([.46,.52,.32])
        lower[:2]-=distance*((direction<0)|(drift<-.001))
        upper[:2]+=distance*((direction>0)|(drift>.001))
        origin=grid['origin']-start
        step=float(grid['resolution'])
        lo=np.floor((lower-origin)/step).astype(int)
        hi=np.floor((upper-origin)/step).astype(int)+1
        if np.any(lo<0) or np.any(hi>grid['state'].shape):
            continue
        box=tuple(map(slice,lo,hi))
        state=grid['state'][box]
        if np.any(state==1) or np.any(grid['measured'][box] &
                                     (grid['log_odds'][box]>=np.log(.85/.15))):
            continue
        # Only for the explicit known-launch control comparison. All observed
        # obstacles still veto. The box is fixed in the initial local frame.
        if (launch is not None and np.all(start+lower>=launch[0])
                and np.all(start+upper<=launch[1])):
            return limit
        clear=True
        for axis in (0,1):
            for sign in (-1,1):
                if sign*direction[axis]<=0 and sign*drift[axis]<=.001:
                    continue
                edges=origin[axis]+(np.arange(lo[axis],hi[axis])+(sign>0))*step
                if np.any(np.moveaxis(state,axis,0)[sign*edges>.16]!=0):
                    clear=False
        if clear:
            return limit
    return 0.


def stereo_sections(packet, baseline, fb, shift, *, navigation=False):
    """Retain both sightlines of each left-right validated stereo correspondence."""
    from probability_map import stereo_support, DEPTH_LIMIT_M
    from guarded_stereo_rays import free_depth, navigation_depth, reserve_voxel_end
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_quat(packet['rotation'])
    xyz=packet['xyz']
    z=rotation.inv().apply(xyz-packet['center'])[:,2]
    valid=(z>=.7)&(z<=DEPTH_LIMIT_M)&np.isfinite(xyz).all(axis=1)
    xyz,z=xyz[valid],z[valid]
    if not navigation:
        keep=stereo_support(xyz,z)
        xyz,z=xyz[keep],z[keep]
    depth=navigation_depth(z,fb) if navigation else free_depth(z,fb)
    segments=[]
    for offset in (0.,baseline):
        start=packet['center']+rotation.apply([offset,0.,0.])
        directions=(xyz-start)/z[:,None]
        end=start+directions*reserve_voxel_end(depth,directions)[:,None]
        segments.append((start+shift,end+shift))
    return segments


def visible_sectors(segments,pos):
    # Count unique traversed 10 cm cells. Two eyes on one cell count once.
    seen=[]
    for center,ends in segments:
        for plane in (.55,.65,.75,.85):
            dx=pos[0]+plane-center[0]
            vec=ends[ends[:,0]>pos[0]+plane]-center
            if dx<=0 or not len(vec):
                continue
            yz=center[1:]-pos[1:]+vec[:,1:]*(dx/vec[:,:1])
            yz=yz[(abs(yz[:,0])<.35)&(abs(yz[:,1])<.22)]
            bins=np.unique(np.floor(yz/.1),axis=0)
            seen.extend((plane,y,z) for y,z in bins)
    out=np.zeros((3,2),int)
    for _,y,z in set(seen):
        out[0 if y< -1 else 2 if y>=1 else 1,int(z>=0)]+=1
    return out


def exploration_speed(grid, pos, drift, raw, travel, segments=(), *, rolling=False):
    """Isolated clear-water experiment only. This does not certify the blind zone."""
    if (raw[0]<=abs(raw[1]) or np.linalg.norm(drift)>.02 or abs(drift[1])>.01
            or travel+stopping_m(.02)+.02*.25>.10):
        return 0.
    lo=np.floor((pos+[-.46,-.52,-.42]-grid['origin'])/.1).astype(int)
    hi=np.floor((pos+[.90,.52,.32]-grid['origin'])/.1).astype(int)+1
    if np.any(lo<0) or np.any(hi>grid['state'].shape):
        return 0.
    box=tuple(map(slice,lo,hi))
    state=grid['state'][box]
    if np.any(state==1) or grid['raw_sonar'][box].any():
        return 0.
    optical=(grid['dense_frames'][box]>0)|(grid['weak_hits'][box]>0)|(grid['hit_count'][box]>0)
    limit=.02
    if optical.any():
        # Use nearest voxel face. Keep the full cruise braking margin even
        # while slowing down. The old single-step test retains its full veto.
        nearest=grid['origin'][0]+.1*(lo[0]+np.flatnonzero(optical.any(axis=(1,2)))[0])-pos[0]
        if not rolling or nearest<=.46+stopping_m(.02)+.02*.25:
            return 0.
        limit=.01
    delta=grid['origin']+.1*(lo+np.argwhere(state==0)+.5)-pos
    band=delta[(delta[:,0]>.5)&(delta[:,0]<.9)]
    sectors=np.histogram2d(band[:,1],band[:,2],
                           bins=[[-.35,-.1,.1,.35],[-.22,0.,.22]])[0]
    return limit if (np.maximum(sectors,visible_sectors(segments,pos))>=2).all() else 0.


class ProbeWindow:
    """10 cm per fresh stereo observation. The default total envelope is 20 cm."""
    def __init__(self, renew=False, forward_only=False):
        self.forward_only=forward_only
        self.slow=False
        self.renew=renew
        self.reference=None
        self.credit=0.
        self.confirmations=0
        self.stamp=None
        self.anchor=None
        self.exhausted=False

    def limit(self,travel):
        # A smaller stopping reserve applies only after slowing down, never
        # just because a smaller speed was requested.
        return .01 if self.forward_only and travel>=.39 and self.slow else .02

    def forward_request(self, travel, cap, raw):
        # Leave tracking margin below the measured slow-speed threshold.
        # Only limit() may reduce the reserve, using the actual velocities.
        if self.forward_only and travel >= .39:
            return min(.006, cap, raw)
        return min(cap, raw)

    def check(self, row, pos, now, travel, segments):
        t=row['stereo_stamp']
        # A fluctuating displacement estimate must not restart a finished trial.
        limit=self.limit(travel)
        if self.exhausted or not 0<=travel<=.20+self.credit-limit*.25-stopping_m(limit):
            self.exhausted=True
            return None
        if (not 0<=now-t<1_250_000_000 or self.stamp is not None and t<self.stamp
                or not (visible_sectors(segments,pos)>=2).all()):
            return None
        if self.renew:
            # Fixed-heading simulation only. Renew at most the measured forward
            # advance, never on elapsed time, a reused frame or lateral drift.
            key=(row['epoch'],row['face_restarts'])
            distance=row['face_distance']
            x=pos[0]-row['frame_shift'][0]
            if (distance is None or not np.isfinite([x,distance]).all() or row['face_lost']
                    or not 0<=now-row['stamp']<=500_000_000):
                return None
            if self.reference is None:
                self.reference=key,distance,x
            original,r0,x0=self.reference
            advance=min(r0-distance,x-x0)
            if (key!=original and key[0]==original[0] and row.get('flow_confirmed')
                    and row.get('flow_support',0)>=12 and abs((r0-distance)-(x-x0))<=.035):
                # Preserve the original range, origin and budget on reacquisition.
                self.reference=key,r0,x0
                original=key
                self.confirmations=0
            if key!=original or abs((r0-distance)-(x-x0))>.035:
                self.exhausted=True
                return None
            if t!=self.stamp:
                self.confirmations+=1
                if self.confirmations>=3 and row['face_rate'] is not None:
                    self.credit=max(self.credit,min(.30,advance))
        xy=pos[:2]-row['frame_shift'][:2]
        if t!=self.stamp:
            self.stamp=t
            self.anchor=xy.copy()
        return float(np.linalg.norm(xy-self.anchor)),t+1_250_000_000


def same_cell_segment(row,pos):
    """Metric endpoints within a single unblocked 10 cm cell, fixed B0 only."""
    if len(row['path'])!=1 or any(row.get('blocked_endpoints',(True,True))):
        return None
    cell=np.asarray(row['path'][0])
    target=np.asarray(row['goal'])
    if not (np.all(abs(pos-cell)<=.050001) and np.all(abs(target-cell)<=.050001)):
        return None
    return [pos.tolist(),target.tolist()]


class LiveProbe:
    def __init__(self, run, binary):
        self.run=run
        declared=run/'config_snapshot/declared_launch_box.json'
        self.launch=np.array(json.loads(declared.read_text())) if declared.is_file() else None
        self.explore=(run/'config_snapshot/b0_blind_probe').is_file()
        self.rolling=None
        if (run/'config_snapshot/b0_rolling_probe').is_file():
            self.rolling=ProbeWindow((run/'config_snapshot/b0_renew_probe').is_file(),
                                     (run/'config_snapshot/b0_velocity_bias').is_file())
        self.probe_start=None
        self.segments=()
        self.face=None
        self.ranges=[]
        self.anchor=None
        # Only the limited straight probe can execute forward translation.
        # Do not sample side-slip trajectories and silently discard their Y.
        limits=['-p','FollowPath.min_vel_y:=0.0','-p','FollowPath.max_vel_y:=0.0',
                '-p','FollowPath.vy_samples:=1'] if self.rolling else []
        if self.rolling and self.rolling.forward_only:
            limits.extend(['-p','FollowPath.min_vel_x:=0.0'])
        self.proc=subprocess.Popen(
            [binary,'--ros-args','--params-file',str(Path(__file__).with_name('humble.yaml')),
             '--log-level','fatal',*limits], stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,
            env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='214'))

    def query(self, grid, row):
        try:
            odom=json.loads((self.run/'dwb_state.json').read_text())
        except FileNotFoundError:
            return dict(status='NO_ODOM')
        if odom['epoch']!=row['epoch'] or abs(odom['tick']-row['stamp'])>500_000_000:
            return dict(status='STALE_ODOM')
        # Pilot measurements in local NED/FRD. DWB uses sweep_shadow/FLU.
        pos=np.array(odom['xyz'])*[1,-1,-1]+row['shift']
        yaw=-odom['yaw']
        vel=np.array(odom['vel'])*[1,-1]
        if (not np.isfinite([*pos,yaw,*vel]).all() or np.linalg.norm(vel)>MAX_SPEED_MPS
                or np.linalg.norm(pos-row['start'])>.035 or abs(yaw)>.05):
            return dict(status='OFF_AXIS')
        launch=None
        if self.launch is not None:
            if self.anchor is None:
                self.anchor=(row['epoch'],pos-row.get('frame_shift',row['shift']))
            if row['epoch']!=self.anchor[0]:
                return dict(status='EPOCH_CHANGE')
            launch=self.launch+self.anchor[1]+row.get('frame_shift',row['shift'])
        # Anchor and travelled distance are in the corrected local frame.
        error=np.asarray(row['goal'])-pos
        if launch is not None:
            with np.load(self.run/'fls_cloud'/f"{row['stamp']}.npz",allow_pickle=False) as packet:
                distance=face_range(packet)
            if distance is None:
                return dict(status='PROFILE_LOST')
            if self.face is None:
                self.face=(distance-.5,distance,row['stamp'])
            target,previous,stamp=self.face
            dt=(row['stamp']-stamp)/1e9
            if dt>1. or abs(distance-previous)>.04+MAX_SPEED_MPS*dt:
                return dict(status='PROFILE_JUMP')
            self.face=(target,distance,row['stamp'])
            error[0]=distance-target
            row['face_error']=float(error[0])
            self.ranges.append((row['stamp'],distance))
            self.ranges=[x for x in self.ranges if row['stamp']-x[0]<=1_000_000_000]
            # Fixed-yaw docking servo takes over from DWB inside the launch
            # box. A single-cell route is sufficient only for this local mode.
            if (np.linalg.norm(error)<.18 and row['path'] and len(self.ranges)>=3
                    and np.all(pos+[-.65,-.72,-.42]>=launch[0])
                    and np.all(pos+[.65,.72,.32]<=launch[1])):
                sec=np.array([(t-row['stamp'])*1e-9 for t,_ in self.ranges])
                rate=-float(np.polyfit(sec,[d for _,d in self.ranges],1)[0])
                if not abs(rate)<=MAX_SPEED_MPS:
                    return dict(status='PROFILE_RATE')
                arrived=np.linalg.norm(error)<.075
                v=hold_velocity(error[:2]) if arrived else error[:2]*min(.4,.035/np.linalg.norm(error[:2]))
                drift=world_xy(yaw,vel)
                cap=min(speed_limit(grid,pos,v,drift,launch),
                        speed_limit(grid,pos,v,np.array([rate,drift[1]]),launch))
                return dict(status='HOLD' if arrived else 'OK',tick=odom['tick'],pos=pos.tolist(),
                            known_launch=True,servo=True,range_rate=rate,cap=cap,v_ne=(v*[1,-1]).tolist())
        route=row
        if len(row['path'])<2:
            if not (launch is None and self.rolling and self.rolling.forward_only and row.get('flow_confirmed')):
                return dict(status='NO_PATH')
            segment=same_cell_segment(row,pos)
            if segment is None:
                return dict(status='NO_PATH')
            # Keep the original discrete path for audit. The plugin needs two
            # metric poses. All probe, expiry, corner and braking checks remain.
            route=dict(row,path=segment)
            row['same_cell_segment']=segment
        cells,xy,path=window(grid,pos,route,180)
        path=path[:6]
        key='live_'+str(row['stamp'])
        fields=[key,80,80,.1,-4,-4,*xy,len(path),yaw,*vel,*path.ravel(),*cells.T.ravel()]
        self.proc.stdin.write(' '.join(map(str,fields))+'\n')
        self.proc.stdin.flush()
        if not select.select([self.proc.stdout],[],[],2.)[0]:
            raise TimeoutError('DWB result timeout')
        reply=self.proc.stdout.readline().split()
        if reply[:2]!=['RESULT',key]:
            raise RuntimeError('DWB response mismatch')
        if reply[2]!='OK':
            return dict(status='REJECT')
        x,y,w,ms=map(float,reply[3:])
        v=world_xy(yaw,[x,y])
        if not np.isfinite([x,y,w,ms]).all() or np.linalg.norm(v)>.050001 or abs(w)>1e-6:
            return dict(status='INVALID')
        raw=v
        v=terminal_velocity(raw,error[:2],launch)
        if self.explore:
            if self.probe_start is None:
                self.probe_start=(row['epoch'],pos-row.get('frame_shift',row['shift']),None)
            epoch,origin,begin=self.probe_start
            travel=float(np.linalg.norm(pos[:2]-row.get('frame_shift',row['shift'])[:2]-origin[:2]))
            step=travel
            expires=(begin if begin is not None else odom['tick'])+5_000_000_000
            if self.rolling:
                rate=row.get('face_rate')
                self.rolling.slow=(rate is not None and abs(rate)<=.01 and np.linalg.norm(vel)<=.01)
                budget=self.rolling.check(row,pos,odom['tick'],travel,self.segments)
                if self.rolling.renew:
                    row['renewed_m']=self.rolling.credit
                    row['observations']=self.rolling.confirmations
                if budget is None:
                    return dict(status='BUDGET_END' if self.rolling.exhausted else 'WINDOW_STOP',travel=travel)
                step,expires=budget
            cap=exploration_speed(grid,pos,world_xy(yaw,vel),raw,step,self.segments,
                                  rolling=self.rolling is not None)
            if self.rolling and self.rolling.forward_only and travel>=.39:
                cap=min(cap,.01)
            if epoch!=row['epoch'] or odom['tick']>=expires or not cap:
                return dict(status='PROBE_STOP',travel=travel,raw_ne=(raw*[1,-1]).tolist(),
                            drift=world_xy(yaw,vel).tolist(),step=step)
            if begin is None:
                self.probe_start=(epoch,origin,odom['tick'])
            request = (self.rolling.forward_request(travel, cap, raw[0])
                       if self.rolling else min(cap, raw[0]))
            return dict(status='OK',probe=True,known_launch=False,tick=odom['tick'],
                        raw_ne=(raw*[1,-1]).tolist(),v_ne=[float(request),0.],cap=cap,travel=travel,
                        expires=expires,ms=ms,pos=pos.tolist())
        check={}
        limit=speed_limit(grid,pos,v,world_xy(yaw,vel),launch,yaw=yaw,diagnostics=check)
        if check:
            row['near_field']=check
        return dict(status='OK',known_launch=launch is not None,terminal=v is not raw,
                    raw_ne=(raw*[1,-1]).tolist(),tick=odom['tick'],v_ne=(v*[1,-1]).tolist(),
                    cap=limit,ms=ms,start_cost=int(cells[40,40]),pos=pos.tolist())
