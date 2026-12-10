"""Simulation-only standardized Joy stimulus and B0 truth hold control probe."""

from collections import OrderedDict
from math import atan2, cos, sin
import os
from pathlib import Path
import sys
import time

import numpy as np
from sensor_msgs.msg import Joy
from scipy.spatial.transform import Rotation
from stonefish_control.controllers.position_controller import PositionController
from visualization_msgs.msg import Marker

from hold_smoke_topics import CONTACTS, CONTACT_PREFIX, JOY_TOPIC
from station_hold import JoystickSample, PoseSample, StationHold, VelocitySample


ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'evidence/phase2/stage2-acceptance-20261208'))
import pilot as base

PUSH_FROM_S=1.
RELEASE_S=4.5
NOMINAL_PUSH_SPEED_MPS=.30
HOLD_NS=10_000_000_000
RUN_LIMIT_NS=24_000_000_000


def world_xy(yaw, xy):
    c,s=cos(yaw),sin(yaw)
    x,y=xy
    return c*x-s*y,s*x+c*y


def wrap(v):
    return atan2(sin(v),cos(v))


class HoldSmoke(base.Pilot):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if self.args.feedback_source!='truth':
            raise ValueError('hold smoke accepts only the explicit B0 truth comparison')
        gains=base.params(self.args.config/'hybrid_controller.yaml')
        dyn=base.params(self.args.config/'dynamics_params.yaml')
        vel=gains['velocity_mode']
        inner=gains['cascade']['inner_loop']
        self.velocity=PositionController(
            np.array(inner['Kp']),np.array(inner['Kd']),np.array(inner['Ki']),np.array(inner['Kb']),
            dyn['mass'],dyn['inertial']['izz'],vel['max_force'],vel['max_torque'],
            inner['integral_safety_factor'],control_mode='velocity')
        self.hold=StationHold()
        self.joy_pub=self.create_publisher(Joy,JOY_TOPIC,20)
        self.create_subscription(Joy,JOY_TOPIC,self.on_joy,20)
        self.joys=OrderedDict()
        self.pressures=OrderedDict()
        self.joy=None
        self.last_generated_tick=0
        self.last_mode=None
        self.hold_since=None
        self.contact=None
        for name in CONTACTS:
            self.create_subscription(Marker, CONTACT_PREFIX+name, self.on_contact, 10)

    def on_contact(self,msg):
        self.contact=msg.ns or 'unlabelled_contact'

    def on_joy(self,msg):
        if len(msg.axes)==4:
            t=base.stamp(msg.header.stamp)
            self.put(self.joys,t,JoystickSample(t,tuple(msg.axes)))

    def on_pressure(self,msg):
        super().on_pressure(msg)
        if self.pressure and self.pressure[0]==base.stamp(msg.header.stamp):
            self.put(self.pressures,self.pressure[0],self.pressure[1])

    def emit_joy(self, elapsed):
        if self.last_generated_tick==self.tick:
            return
        self.last_generated_tick=self.tick
        msg=Joy()
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(self.tick,base.NS)
        msg.axes=[1. if PUSH_FROM_S<=elapsed<RELEASE_S else 0.,0.,0.,0.]
        self.joy_pub.publish(msg)

    def fail(self, reason):
        self.send()
        self.report('run_failed',reason=reason)
        self.exit_code=2

    def alignment(self, t, epoch):
        # Only use matched valid feedback in the same epoch. Depth is the
        # last causal pressure sample, with its actual age preserved in the log.
        ticks=[ts for ts in self.health.keys() & self.odom.keys()
               if self.health[ts].get('clock_map_id')==epoch
               and self.health[ts].get('horizontal_valid') is True
               and self.health[ts].get('time_status')=='valid']
        lo=max((s for s in ticks if s<=t),default=None)
        hi=min((s for s in ticks if s>=t),default=None)
        z=max((s for s in self.pressures if s<=t),default=None)
        if lo is None or hi is None or z is None or hi-lo>60_000_000 or t-z>150_000_000:
            return None,None
        a,b=[self.odom[s].pose.pose for s in (lo,hi)]
        off=0. if hi==lo else (t-lo)/(hi-lo)
        xy=tuple(getattr(a.position,k)+off*(getattr(b.position,k)-getattr(a.position,k)) for k in ('x','y'))
        yaw=lambda q:Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]
        ya,yb=yaw(a.orientation),yaw(b.orientation)
        return PoseSample(t,epoch,xy,self.pressures[z],wrap(ya+off*wrap(yb-ya))), t-z

    def step(self):
        if self.exit_code is not None:
            return
        if self.started is None:
            return super().step()
        if self.finished is not None:
            return super().step()
        if self.bad_clock or time.monotonic()-self.wall_tick>.5:
            return self.fail('clock_stale_or_regressed')
        if self.tick==self.prev:
            return
        dt=min(.04,(self.tick-self.prev)/base.NS)
        self.prev=self.tick
        elapsed=(self.tick-self.started)/base.NS
        if self.tick-self.started>RUN_LIMIT_NS:
            return self.fail('did_not_hold_for_10s_before_smoke_deadline')
        self.emit_joy(elapsed)
        sample=self.admitted()
        depth=self.pressure
        if not (sample and depth and 0<=self.tick-depth[0]<=150_000_000):
            return self.fail('unavailable_truth_feedback_or_bar30')
        pose,vel,stamp=sample
        status=self.health[stamp]
        if not (0<=self.tick-stamp<=250_000_000 and status['time_status']=='valid'
                and status['truth_comparison'] is True):
            return self.fail('unadmitted_truth_source_stamp')
        epoch=status['clock_map_id']
        p=PoseSample(stamp,epoch,tuple(pose[:2]),depth[1],pose[5])
        v=VelocitySample(stamp,epoch,world_xy(pose[5],vel[:2]))

        if self.contact or not self.in_open_b0(p.ne_m,p.depth_m):
            return self.fail('b0_contact_or_fixture_corridor')
        # Don't skip a centre-edge on DDS jitter. A short queue lets the
        # exact trigger time be bracketed by arriving admitted poses.
        upcoming=min((s for s in self.joys if s<=stamp and
                      (self.joy is None or s>self.joy.stamp_ns)),default=None)
        if upcoming is not None:
            self.joy=self.joys[upcoming]
        if self.joy is None:
            return self.send(fz=self.z_ff)
        edge,pressure_age=self.alignment(self.joy.stamp_ns,epoch)
        planned=self.hold.step(self.tick,self.joy,p,v,enabled=True,trigger_pose=edge,
            can_move=lambda d:self.in_open_b0(np.asarray(p.ne_m)+.65*np.array(d),p.depth_m))
        if planned.reason not in {'locked_on_release','braking','returning','holding','rebrake',
                                   'return_direction_restricted','manual','no_fresh_release_edge'}:
            return self.fail(planned.reason)
        reset=planned.reset_integrators or (self.last_mode=='brake' and planned.mode=='return')
        if reset:
            self.velocity.reset()
            self.z_integral=0.
        self.last_mode=planned.mode
        heading=planned.target.yaw_rad if planned.target else self.anchor[3]
        z_ref=planned.target.depth_m if planned.target else self.anchor[2]
        speed=(NOMINAL_PUSH_SPEED_MPS*planned.manual_axes[0],0.) if planned.mode=='manual' and planned.manual_axes else world_xy(-pose[5],planned.velocity_ne_mps)
        tau,_=self.velocity.compute_control(
            np.array((0.,0.,0.,heading)),pose,vel,dt,np.array((*speed,0.,0.)))
        zerr=z_ref-depth[1]
        self.z_integral=float(np.clip(self.z_integral+zerr*dt,-.6,.6))
        fz=float(np.clip(self.z_ff+self.z_p*zerr-self.z_d*self.pressure_velocity+
                         self.z_i*self.z_integral,-self.z_max,self.z_max))
        # The stock velocity loop supplies force for zero reference while
        # braking. Direction veto never issues a position command.
        command=tuple(map(float,(tau[0],tau[1],fz,tau[-1])))
        self.send(*command)
        self.report('hold_sample',mode=planned.mode,reason=planned.reason,ne_m=tuple(pose[:2]),
                    velocity_ne_mps=v.ne_mps,lock_ne_m=planned.target.ne_m if planned.target else None,
                    lock_stamp_ns=planned.target.stamp_ns if planned.target else None,
                    lock_depth_m=planned.target.depth_m if planned.target else None,
                    lock_yaw_rad=planned.target.yaw_rad if planned.target else None,
                    reset_integrators=reset, pose_stamp_ns=stamp,joy_stamp_ns=self.joy.stamp_ns,
                    pressure_age_ns_at_release=pressure_age if planned.reason=='locked_on_release' else None,
                    filtered_speed_mps=planned.filtered_speed_mps,velocity_reference_body_mps=speed,
                    depth_m=depth[1],yaw_rad=pose[5],
                    wrench_frd=command,translation_permitted=planned.translation_permitted)
        if planned.mode=='hold' and planned.translation_permitted:
            if self.hold_since is None:
                self.hold_since=self.tick
        else:
            self.hold_since=None
        if self.hold_since is not None and self.tick-self.hold_since>=HOLD_NS:
            self.finished=self.tick
            self.report('task_finished',loss_count=0,recovery_count=0,task_reference_completed=True,paused_ns=0)

    def in_open_b0(self, ne, depth):
        # Purpose-built geometry boundary for this straight, clear-water
        # smoke only (known surveyed simulation space, no claim of live sensing).
        d=np.asarray(ne)-self.anchor[:2]
        x,y=world_xy(-self.anchor[3],d)
        return -.45<=x<=1.85 and abs(y)<=.32 and 2.12<=depth<=2.93


if __name__=='__main__':
    if os.environ.get('STAGE4_B0_HOLD_SMOKE')!='1':
        raise SystemExit('use only the isolated B0 hold-smoke wrapper')
    base.Pilot=HoldSmoke
    raise SystemExit(base.main())
