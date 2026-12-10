"""Isolated phase-2 comparison task; only the unified feedback API drives the pilot."""
import argparse
from collections import OrderedDict
import json
from math import cos, sin
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseStamped, WrenchStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from stonefish_control.controllers.position_controller import PositionController
import yaml


NS = 1_000_000_000
BODY = 'bluerov2/base_link'
TASK_SECONDS = 24.0
DEPTH_AGE_NS = 300_000_000
POSE_AGE_NS = 350_000_000


def stamp(t):
    return NS*t.sec+t.nanosec


def ramp(t):
    a = min(1.,max(0.,t))
    return .5-.5*cos(np.pi*a)


def reference(anchor, elapsed):
    """Same forward, turn, second leg and final observation pause in each source mode."""
    yaw = anchor[3] + .35*ramp((elapsed-8.)/5.)
    a = .55*ramp(elapsed/8.)
    b = .35*ramp((elapsed-13.)/7.)
    north = anchor[0]+a*cos(anchor[3])+b*cos(anchor[3]+.35)
    east = anchor[1]+a*sin(anchor[3])+b*sin(anchor[3]+.35)
    return np.array([north,east,anchor[2],yaw])


def params(path):
    tree=yaml.safe_load(path.read_text())
    return (next(iter(tree.values()))['ros__parameters'] if 'ros__parameters' not in tree
            else tree['ros__parameters'])


class Pilot(Node):
    def __init__(self, args, trace):
        super().__init__('stage2_comparison_pilot')
        self.args,self.trace=args,trace
        gains=params(args.config/'hybrid_controller.yaml')
        dyn=params(args.config/'dynamics_params.yaml')
        g=lambda name: gains.get('position_mode',{}).get(name,gains.get(f'position_mode.{name}'))
        self.position=PositionController(np.array(g('Kp')),np.array(g('Kd')),np.array(g('Ki')),np.array(g('Kb')),
                                         dyn['mass'],dyn['inertial']['izz'],g('max_force'),g('max_torque'),
                                         g('integral_safety_factor'))
        self.z_p,self.z_d,self.z_i=[float(g(k)[2]) for k in ('Kp','Kd','Ki')]
        self.z_max=float(g('max_force'))
        self.z_ff=dyn['residual_buoyancy_force']
        self.scope_density=float(yaml.safe_load((args.config/'condition.yaml').read_text()).get('water_density_kg_m3',1031.0))
        self.tick=self.prev=0
        self.wall_tick=time.monotonic()
        self.odom,self.health=OrderedDict(),OrderedDict()
        self.pressure=None
        self.pressure_velocity=0.
        self.z_integral=0.
        self.anchor=None
        self.qualified_since=None
        self.first=self.started=self.finished=None
        self.loss=False
        self.loss_count=0
        self.recovery_count=0
        self.recovery_stamps=set()
        self.pause_source_ns=None
        self.paused_ns=0
        self.bad_clock=False
        self.exit_code=None
        self.release_future=self.current_future=None
        self.controller_tick=0
        self.wrench=self.create_publisher(WrenchStamped,'/bluerov2/thruster_manager/input_stamped',10)
        self.event=self.create_publisher(String,'/stage2/pilot/event',16)
        self.reference_pub=self.create_publisher(PoseStamped,'/stage2/pilot/reference',16)
        self.last_reference_tick=0
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/stage2/feedback/odometry',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(String,'/stage2/feedback/status',self.on_status,32)
        self.create_subscription(FluidPressure,'/stage2/feedback/depth',self.on_pressure,qos_profile_sensor_data)
        self.currents=self.create_client(Trigger,'/stage1_sim/enable_currents')
        self.support=self.create_client(SetBool,'/stage2_comparison/support')
        self.timer=self.create_timer(.02,self.step,clock=RclClock(clock_type=ClockType.STEADY_TIME))

    def report(self, name, **fields):
        row=dict(event=name,source_ns=self.tick,feedback_source=self.args.feedback_source,**fields)
        line=json.dumps(row,allow_nan=False)
        self.trace.write(line+'\n')
        self.event.publish(String(data=line))

    def on_clock(self,m):
        t=stamp(m.clock)
        if self.tick and t<self.tick:
            self.bad_clock=True
        if t>self.tick:
            self.tick=t
            self.wall_tick=time.monotonic()

    @staticmethod
    def put(store,t,data):
        store[t]=data
        while len(store)>16:
            store.popitem(last=False)

    def on_odom(self,m):
        if (m.header.frame_id,m.child_frame_id)==('local_ned',BODY):
            self.put(self.odom,stamp(m.header.stamp),m)

    def on_pressure(self,m):
        t=stamp(m.header.stamp)
        if t<=0 or m.header.frame_id!='bluerov2/pressure' or not np.isfinite(m.fluid_pressure) or m.fluid_pressure<=0:
            self.pressure=None
            return
        z=m.fluid_pressure/(self.scope_density*9.81)
        if self.pressure:
            old,z0,_=self.pressure
            if t<=old:
                return
            if t-old<=DEPTH_AGE_NS:
                self.pressure_velocity=.65*self.pressure_velocity+.35*(z-z0)*NS/(t-old)
            else:
                self.pressure_velocity=0.
        self.pressure=(t,z,time.monotonic())

    def on_status(self,m):
        try:
            row=json.loads(m.data)
            t=int(row['source_ns'])
        except (ValueError,KeyError,TypeError):
            return
        if row.get('feedback_source')==self.args.feedback_source:
            self.put(self.health,t,row)

    def admitted(self):
        if not self.health:
            return None
        newest=self.health[next(reversed(self.health))]
        if newest.get('horizontal_valid') is not True:
            return None
        ticks=[t for t in self.health.keys() & self.odom.keys() if 0<=self.tick-t<=POSE_AGE_NS
               and self.health[t].get('horizontal_valid') is True]
        if not ticks:
            return None
        chosen=max(ticks)
        m=self.odom[chosen]
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v,w=m.twist.twist.linear,m.twist.twist.angular
        try:
            euler=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')
        except ValueError:
            return None
        pose=np.array([p.x,p.y,p.z,*euler]); vel=np.array([v.x,v.y,v.z,w.x,w.y,w.z])
        if self.health[chosen].get('pose_valid_axes') == [0,1,5]:
            # Formal horizontal-only interface, pressure is separate. Do not
            # use the old numeric tilt fields to rotate or damp XY commands.
            pose[3:5]=0.
        return (pose,vel,chosen) if np.isfinite(pose).all() and np.isfinite(vel).all() else None

    def send(self, fx=0.,fy=0.,fz=0.,yaw=0.):
        m=WrenchStamped()
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(self.tick,NS)
        m.header.frame_id=BODY
        m.wrench.force.x,m.wrench.force.y,m.wrench.force.z,m.wrench.torque.z=map(float,(fx,fy,fz,yaw))
        self.wrench.publish(m)

    def step(self):
        if not self.tick:
            return
        if self.bad_clock or time.monotonic()-self.wall_tick>.5:
            self.send()
            self.report('run_failed', reason='clock_stale_or_regressed')
            self.exit_code=2
            return
        if self.first is None:
            self.first=self.tick
            self.report('run_started')
        if self.tick==self.prev:
            return
        dt=min(.10,(self.tick-self.prev)/NS) if self.prev else .02
        self.prev=self.tick
        if self.started is None and self.tick-self.first>15*NS:
            self.send()
            self.report('run_failed', reason='not_ready_before_start_deadline')
            self.exit_code=2
            return
        if self.current_future is None and self.currents.service_is_ready():
            self.current_future=self.currents.call_async(Trigger.Request())
        if not (self.current_future and self.current_future.done() and self.current_future.result().success):
            return
        sample=self.admitted()
        depth=self.pressure
        if depth and (not 0<=self.tick-depth[0]<=DEPTH_AGE_NS or time.monotonic()-depth[2]>.5):
            depth=None
        if self.anchor is None:
            if not (sample and depth):
                self.qualified_since=None
                return
            if self.qualified_since is None:
                self.qualified_since=self.tick
            if not (self.support.service_is_ready() and self.tick-self.first>=6*NS
                    and self.tick-self.qualified_since>=750_000_000):
                return
            pose,_,_=sample
            self.anchor=np.array([pose[0],pose[1],depth[1],pose[5]])
            self.release_future=self.support.call_async(SetBool.Request(data=False))
            self.report('support_release_requested',anchor=self.anchor.tolist(),qualified_since_ns=self.qualified_since)
        if not self.release_future.done():
            return
        if not self.release_future.result().success:
            self.report('run_failed', reason='physical_support_release_failed')
            self.exit_code=2
            return
        if self.started is None:
            self.started=self.tick
            self.report('task_started',anchor=self.anchor.tolist())
        if self.finished is None and sample is None and not self.loss:
            self.loss=True
            self.loss_count+=1
            self.pause_source_ns=self.tick
            self.recovery_stamps.clear()
            self.position.reset()
            self.report('tracking_loss',depth_still_valid=depth is not None)
        if self.args.resume_bench_task and self.finished is None and self.loss:
            if sample is None:
                self.recovery_stamps.clear()
            elif sample[2] > self.pause_source_ns:
                self.recovery_stamps.add(sample[2])
            if len(self.recovery_stamps)>=2:
                self.paused_ns+=self.tick-self.pause_source_ns
                self.position.reset()
                self.report('tracking_resumed',source_state_ns=sample[2],pause_ns=self.tick-self.pause_source_ns)
                self.loss=False
                self.recovery_count+=1
                self.pause_source_ns=None
            elif self.tick-self.pause_source_ns>2*NS or self.tick-self.started>45*NS:
                self.send()
                self.report('run_failed',reason='bench_reference_recovery_not_available')
                self.exit_code=2
                return
        paused=(self.tick-self.pause_source_ns) if (self.args.resume_bench_task and self.pause_source_ns is not None) else 0
        elapsed=(self.tick-self.started-self.paused_ns-paused)/NS
        target=reference(self.anchor,elapsed)
        if self.tick-self.last_reference_tick>=100_000_000:
            m=PoseStamped()
            m.header.stamp.sec,m.header.stamp.nanosec=divmod(self.tick,NS)
            m.header.frame_id='local_ned'
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,target[:3])
            m.pose.orientation.z,m.pose.orientation.w=sin(target[3]/2),cos(target[3]/2)
            self.reference_pub.publish(m)
            self.last_reference_tick=self.tick
        if elapsed>=TASK_SECONDS and self.finished is None:
            self.finished=self.tick
            self.report('task_finished',loss_count=self.loss_count,recovery_count=self.recovery_count,
                        task_reference_completed=not self.loss,paused_ns=self.paused_ns,target_local=target.tolist())
        if self.finished:
            # §7.1 keeps recording five seconds after the task. That tail is
            # not a second commanded hold, and cannot relabel the task outcome.
            self.send()
            if self.tick-self.finished>=5_250_000_000:
                self.report('run_finished',loss_count=self.loss_count,recovery_count=self.recovery_count,
                            task_reference_completed=not self.loss,paused_ns=self.paused_ns)
                self.exit_code=0
            return
        xy,yaw=(0.,0.),0.
        if sample is not None and not self.loss:
            pose,vel,_=sample
            planar_pose=pose.copy(); planar_pose[2]=target[2]
            planar_vel=vel.copy(); planar_vel[2]=0.
            tau,_=self.position.compute_control(target,planar_pose,planar_vel,dt)
            xy,yaw=tau[:2],tau[-1]
        if depth:
            error=target[2]-depth[1]
            self.z_integral=float(np.clip(self.z_integral+error*dt,-.6,.6))
            z=float(np.clip(self.z_ff+self.z_p*error-self.z_d*self.pressure_velocity+self.z_i*self.z_integral,
                            -self.z_max,self.z_max))
        else:
            self.z_integral,z=0.,0.
        self.send(*xy,z,yaw)


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    modes = ('fusion',) if os.environ.get('STAGE3_B1_FIDUCIAL_AID') == '1' else ('truth','svin2')
    cli.add_argument('--feedback-source',required=True,choices=modes)
    cli.add_argument('--config',required=True,type=Path)
    cli.add_argument('--trace',required=True,type=Path)
    cli.add_argument('--resume-bench-task',action='store_true',help='pause this test reference, resume from two new valid states; no automatic migration of lockpoints')
    a=cli.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('STAGE2_ACCEPTANCE')!='1':
        cli.error('use only the isolated acceptance runner')
    rclpy.init(args=[])
    with a.trace.open('x',buffering=1) as trace:
        node=Pilot(a,trace)
        try:
            while rclpy.ok() and node.exit_code is None:
                rclpy.spin_once(node,timeout_sec=.05)
            return node.exit_code if node.exit_code is not None else 2
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    raise SystemExit(main())
