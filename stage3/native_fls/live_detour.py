"""Isolated Stonefish fixed-depth detour. Native odometry only, no scene input."""
from pathlib import Path
import sys
from xml.etree import ElementTree
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from native_fls.navigation import ODOM, events, integrate, local_grid, plan, ProbabilityMap, read_stereo_rig
from dwb_shadow.incremental import probe
from rolling_motion import world_xy, velocity_wrench
from native_fls.motion_guard import guard, CORNER_NS
from pillar_corner_ranges import TOPICS, nearest
from local_mapping_odom import source_ns
from local_passage import scan_window
from native_fls.station import StationObserver, StationBrake


SIDE_SPEED=.02


def publish_maps(run):
    scene=run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    prescan=(run/'config_snapshot/detour-prescan').exists()
    observer=StationObserver()
    volume=ProbabilityMap(check_isolation=True)
    last=0
    for event in events(run,True,live_pillar=True,native=True,fast_poll=True):
        stamp,channel,path,_=event
        integrate(volume,event,fb)
        with np.load(path) as packet:
            pose_only = not channel and not len(packet['xyz'])
            if not pose_only:
                observer.update(stamp,channel,packet)
            if channel:
                continue
            pos=packet['body_xyz']
            front=packet['forward'].copy()
        if not pose_only:
            volume.record_center(stamp,volume.epoch,pos)
        if stamp-last<150_000_000:
            continue
        last=stamp
        front[2]=0.
        front/=np.linalg.norm(front)
        right=np.array([front[1],-front[0],0.])
        grid=local_grid(volume,pos,pos+front,frame=ODOM)
        preview,_=plan(grid,pos,pos+front)
        side_path=False
        if preview['blocked_endpoints']==[False,True]:
            side,_=plan(grid,pos,pos+.5*right)
            side_path=bool(side['path'])
        tmp=run/'pending-detour.npz'
        blocked=scan_window(grid,pos,'starboard')['blocked'] if prescan else -1
        np.savez(tmp,**grid,pose_only=pose_only,scan_blocked=blocked,station=observer.read(stamp),body=pos,front=front,blocked=preview['blocked_endpoints'],
                 right_path=side_path)
        tmp.replace(run/'detour.npz')


def direction(grid,now,epoch,pos,yaw,drift,*,damped=False,weight_isolated=False,b0_footprint=False):
    if not epoch or str(grid['epoch'])!=epoch or str(grid['frame'])!=ODOM:
        return 'frame'
    if not 0<=now-int(grid['stamp'])<=500_000_000:
        return 'map_age'
    if (np.linalg.norm(grid['body']-pos)>.035 or
            np.dot(grid['front'][:2],world_xy(yaw,[1.,0.]))<np.cos(.04)):
        return 'map_pose'
    if grid.get('pose_only',False):
        return 'no_return'
    if grid['blocked'][0] or not grid['blocked'][1]:
        return 'no_preview'
    if not grid['right_path']:
        return 'no_side_path'
    result=probe(grid,pos,world_xy(yaw,[0.,-1.]),drift,yaw,
                 limit=SIDE_SPEED,reconcile=True,retreat=True,damped=damped,weight_isolated=weight_isolated,
                 b0_footprint=b0_footprint)
    return 'right' if result['reason']=='clear' else result['reason']


class ForwardOffset:
    """One bounded B0 reposition, only after a persistent unknown side strip."""
    distance = .05

    def __init__(self):
        self.first = None
        self.start = None
        self.done = False

    def update(self, status, grid, pos, yaw, drift, forward):
        # direction() already verified the live pose, time, preview and side path.
        if self.done or status not in ('unknown_new', 'restart_margin'):
            self.first = None
            if self.start is not None:
                self.done = True
            return status
        epoch, stamp = str(grid['epoch']), int(grid['stamp'])
        if self.start is None:
            if status != 'unknown_new' or np.linalg.norm(drift) > .001:
                self.first = None
                return status
            if (self.first is None or self.first[0] != epoch
                    or not 0 <= stamp-self.first[1] <= 500_000_000):
                self.first = epoch, stamp
                return status
            if stamp == self.first[1]:
                return status
            # This hypothetical stopped pose only selects a candidate. It
            # never authorizes a lateral command or marks a voxel free.
            end = pos + np.r_[world_xy(yaw, [self.distance, 0.]), 0.]
            side = probe(grid, end, world_xy(yaw, [0., -1.]), np.zeros(2), yaw,
                         limit=SIDE_SPEED, reconcile=True, retreat=True, damped=True,
                         weight_isolated=True, restart=True, b0_footprint=True)
            if side['reason'] != 'clear':
                return status
            self.start = epoch, stamp, forward
        key, initial, origin = self.start
        if (epoch != key or not 0 <= stamp-initial <= 5_000_000_000
                or not -.01 <= forward-origin < self.distance):
            self.done = True
            return status
        # Re-evaluate the full forward stopping envelope on every command.
        step = probe(grid, pos, world_xy(yaw, [1., 0.]), drift, yaw,
                     limit=SIDE_SPEED, reconcile=True)
        if step['reason'] != 'clear':
            self.done = True
            return status
        return 'offset_forward'


class RestartGate:
    """Recheck the edge of an unknown strip before resuming a side step."""
    def __init__(self):
        self.blocked = False
        self.first = None

    def update(self, status, grid, pos, yaw, drift, prescan):
        if status != 'right':
            self.first = None
            if status == 'unknown_new':
                self.blocked = True
            return status
        if not self.blocked:
            return status
        result = probe(grid,pos,world_xy(yaw,[0.,-1.]),drift,yaw,
                       limit=SIDE_SPEED,reconcile=True,retreat=True,damped=True,
                       weight_isolated=prescan,restart=True,b0_footprint=prescan)
        if result['reason'] != 'clear':
            self.first = None
            return 'restart_margin'
        epoch, stamp = str(grid['epoch']), int(grid['stamp'])
        if (self.first is not None and epoch == self.first[0]
                and 0 < stamp-self.first[1] <= 500_000_000):
            self.first = None
            self.blocked = False
            return 'right'
        self.first = epoch, stamp
        return 'restart_wait'


def configure(node,run):
    from sensor_msgs.msg import LaserScan, Imu
    from rclpy.qos import qos_profile_sensor_data
    sensors={k:[] for k in (*TOPICS,'gyro')}
    def receive(msg,key):
        stamp=source_ns(msg.header.stamp)
        if sensors[key] and stamp<=sensors[key][-1][0]:
            return
        try:
            if key=='gyro':
                w=msg.angular_velocity
                value=[w.x,w.y,w.z]
            else:
                value=nearest(msg,key)
        except ValueError:
            sensors[key].clear()
            return
        sensors[key].append((stamp,value))
        del sensors[key][:-64]
    for k,topic in TOPICS.items():
        node.create_subscription(LaserScan,topic,lambda m,key=k:receive(m,key),qos_profile_sensor_data)
    node.create_subscription(Imu,'/bluerov2/imu',lambda m:receive(m,'gyro'),qos_profile_sensor_data)
    prescan=(run/'config_snapshot/detour-prescan').exists()
    original=node.position.compute_control
    path=run/'detour.npz'
    previous=None
    last=0
    cache=None
    version=None
    engaged=False
    brake=StationBrake()
    restart=RestartGate()
    offset=ForwardOffset() if prescan and (run/'config_snapshot/detour-offset').exists() else None

    def controlled(target,pose,velocity,dt):
        nonlocal last,previous,cache,version,engaged
        now=node.tick
        state,vel,tick=node.admitted()
        local=world_xy(-node.anchor[3],state[:2]-node.anchor[:2])
        sensors['vel']=[(tick,[vel[0],-vel[1],vel[2],*state[3:]])]
        yaw=-state[5]
        status,drift=guard(sensors,now,yaw)
        if not node.pressure or not 0<=now-node.pressure[0]<=CORNER_NS:
            status='pressure'
        pos=state[:3]*np.array([1.,-1.,-1.])
        if node.pressure:
            pos[2]=-node.pressure[1]
        turning=prescan and (abs(target[3]-node.anchor[3])>1e-6 or abs(state[5]-node.anchor[3])>.04)
        queried = turning or (status=='eligible' and local[0]>=1.35)
        if queried:
            try:
                current=path.stat().st_mtime_ns
                if current!=version:
                    with np.load(path) as f:
                        cache=dict(f)
                    version=current
                epoch=node.health[tick].get('clock_map_id')
                if turning:
                    safe=(epoch and str(cache['epoch'])==epoch and str(cache['frame'])==ODOM
                          and 0<=now-int(cache['stamp'])<=500_000_000
                          and np.linalg.norm(cache['body']-pos)<=.035 and cache['scan_blocked']==0
                          and status in ('eligible','motion','vertical')
                          and max(abs(state[3:5]))<=.10 and abs(state[2]-target[2])<=.10
                          and np.linalg.norm(vel[:2])<=.06
                          and abs(next(w[2] for t,w in reversed(sensors['gyro']) if t<=now))<=.16)
                    if status in ('eligible','motion','vertical'):
                        status='scan' if safe else 'scan_blocked'
                else:
                    status=direction(cache,now,epoch,pos,yaw,drift,damped=True,weight_isolated=prescan,b0_footprint=prescan)
            except (OSError,ValueError,KeyError):
                status='no_map'
        if turning:
            target=target.copy()
            change=np.clip(target[3]-state[5],-.08,.08) if status=='scan' else 0.
            target[3]=state[5]+change
        tau,info=original(target,pose,velocity,dt)
        # The same bounded approach as trial 155. Never resume the scripted
        # reference after handoff. New observations authorize each side step.
        engaged |= status=='right' or local[0]>=1.80
        if engaged and prescan:
            status=restart.update(status,cache,pos,yaw,drift,prescan)
            if offset is not None:
                status=offset.update(status,cache,pos,yaw,drift,local[0])
        mode='off'
        if status in ('right','offset_forward') or not engaged:
            brake.reset()
        if engaged or status.startswith('stale_') or status in ('corner','pressure'):
            if local[1]>=.45:
                status='limit'
            delta=world_xy(state[5],[SIDE_SPEED,0.] if status=='offset_forward' else [0.,SIDE_SPEED])
            tau[:2]=velocity_wrench(state[5],vel[:2],delta,brake=status not in ('right','offset_forward'))
            if (engaged and status in ('unknown_new','no_preview','no_side_path','restart_wait','restart_margin')
                    and cache is not None and drift is not None):
                mode=brake.apply(now,node.health[tick].get('clock_map_id'),cache,state,vel,tau)
        if previous!=status or now-last>=250_000_000:
            node.report('detour',decision=status,station=mode,engaged=bool(engaged),local=local.tolist(),
                        force=tau[:2].tolist(),velocity=vel[:2].tolist(),yaw=float(state[5]),map_ns=int(cache['stamp']) if queried and cache else None)
            previous=status
            last=now
        return tau,info
    node.position.compute_control=controlled


if __name__=='__main__':
    publish_maps(Path(sys.argv[1]))
