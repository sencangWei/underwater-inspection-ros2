"""Simulation-only standardized Joy stimulus and B0 station-hold probe."""

from collections import OrderedDict
import json
from math import atan2, cos, sin
import os
from pathlib import Path
import sys
import time

import numpy as np
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Joy
from scipy.spatial.transform import Rotation
from stonefish_control.controllers.position_controller import PositionController
from visualization_msgs.msg import Marker

from hold_smoke_topics import CONTACTS, CONTACT_PREFIX, JOY_TOPIC
from station_hold import (CONTROL_INTERVAL_S, HoldCommand, JoystickSample, PoseSample, StationHold,
                          VelocitySample, brake_force_with_near_zero_guard,
                          fresh, horizontal_brake_force, reset_velocity_integrators)


ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'evidence/phase2/stage2-acceptance-20261208'))
import pilot as base

PUSH_FROM_S=1.
RELEASE_S=4.5
NOMINAL_PUSH_SPEED_MPS=.30
HOLD_NS=10_000_000_000
RUN_LIMIT_NS=24_000_000_000
CURRENT_ACK_NS=1_000_000_000
RELEASE_SETTLE_LIMIT_NS=4_000_000_000
RELEASE_SETTLE_NS=600_000_000
# B0 native SVIn2 has nominal 100 ms keyframes with 90–110 ms observed spacing.
MAX_RELEASE_BRACKET_NS = {'truth': 60_000_000, 'svin2': 120_000_000}
# #119's two valid simulator stamps bracketed release by 120,000,004 ns.
# Allow the nanosecond representation error (one 4 ns ULP at each end)
# separately from the physical interval. Keep the 120 ms budget and raw stamps.
SVIN2_SIM_STAMP_ROUNDOFF_NS = 8


def world_xy(yaw, xy):
    c,s=cos(yaw),sin(yaw)
    x,y=xy
    return c*x-s*y,s*x+c*y


def wrap(v):
    return atan2(sin(v),cos(v))


class HoldSmoke(base.Pilot):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        pace = float(os.environ.get('STAGE4_SIM_WALL_PACE', '1'))
        if pace < 1.:
            self.timer.timer_period_ns = round(20_000_000 / pace)
        if self.args.feedback_source not in MAX_RELEASE_BRACKET_NS:
            raise ValueError('hold smoke requires a single explicit B0 feedback source')
        gains=base.params(self.args.config/'hybrid_controller.yaml')
        dyn=base.params(self.args.config/'dynamics_params.yaml')
        vel=gains['velocity_mode']
        inner=gains['cascade']['inner_loop']
        self.proportional_brake=os.environ.get('STAGE4_PROPORTIONAL_BRAKE')=='1'
        self.limit_brake_integral=os.environ.get('STAGE4_LIMIT_BRAKE_INTEGRAL')=='1'
        self.brake_kp=inner['Kp'][:2]
        self.brake_force_limit=vel['max_force']
        self.velocity=PositionController(
            np.array(inner['Kp']),np.array(inner['Kd']),np.array(inner['Ki']),np.array(inner['Kb']),
            dyn['mass'],dyn['inertial']['izz'],vel['max_force'],vel['max_torque'],
            inner['integral_safety_factor'],control_mode='velocity')
        self.hold=StationHold()
        physics = self.args.config/'hold_physics.json'
        profile = json.loads(physics.read_text()) if physics.exists() else {}
        self.hold_ns = round(float(profile.get('hold_seconds', HOLD_NS / base.NS)) * base.NS)
        self.run_limit_ns = round(float(profile.get('run_limit_seconds', RUN_LIMIT_NS / base.NS)) * base.NS)
        self.fixture_east_limit = profile.get('fixture_east_limit_m', .32)
        self.rendered_t5 = profile.get('rendered_t5') is True
        self.carry_crossflow_integral = profile.get('carry_crossflow_integral') is True
        self.carry_crossflow_return = profile.get('carry_crossflow_return') is True
        self.crossflow_release_token = None
        self.applied_dob = None
        if os.environ.get('STAGE4_T5_APPLIED_DOB')=='1':
            self.initialize_t5_dob(profile,dyn)
        self.disturbance = profile.get('current_after_hold')
        self.varying_current = profile.get('variable_current')
        self.disturbance_requested = None
        self.disturbance_observed = None
        if self.disturbance is not None:
            target = self.disturbance.get('target_ned_mps')
            if (self.args.feedback_source != 'truth' or profile.get('case') != 'B1'
                    or not isinstance(target, list) or len(target) != 3
                    or any(not isinstance(v, (int, float)) or not np.isfinite(v) for v in target)
                    or target[0] != 0. or target[2] != 0. or not .05 <= target[1] <= .90):
                raise ValueError('expected the B1 scripted truth disturbance profile')
        truth_crossflow = (self.args.feedback_source=='truth' and profile.get('case') in ('B1','T5')
                           and self.disturbance is None and not self.rendered_t5)
        rendered_crossflow = (self.rendered_t5 and self.args.feedback_source=='svin2'
                              and profile.get('case')=='T5' and self.disturbance is None
                              and self.varying_current is not None)
        if self.carry_crossflow_integral and not (truth_crossflow or rendered_crossflow):
            raise ValueError('crossflow integrator transfer requires already-flowing truth or rendered T5 SVIn2')
        if self.carry_crossflow_return and not (self.carry_crossflow_integral and profile.get('case')=='T5'):
            raise ValueError('crossflow return transfer requires T5 with the release transfer enabled')
        if self.varying_current is not None:
            expected_source = 'svin2' if self.rendered_t5 else 'truth'
            if (self.args.feedback_source!=expected_source or profile.get('case')!='T5'
                    or self.disturbance is not None or self.varying_current.get('profile')!='varying_horizontal'
                    or self.varying_current.get('variation')!='both'):
                raise ValueError('expected the canonical T5 joint-current profile with its explicit feedback source')
            if self.rendered_t5:
                lane = json.loads((self.args.config/'render_lane.json').read_text())
                if lane.get('rendered_t5') is not True or lane.get('camera_height')!=720:
                    raise ValueError('rendered T5 requires the matching opt-in camera configuration')
            sys.path.insert(0,str(ROOT/'stage1/tools'))
            from current_profile import update_period, velocity_at
            self.current_velocity_at = velocity_at
            self.current_period_ns = round(update_period(self.varying_current)*base.NS)
            self.current_index = -1
            self.current_requests = OrderedDict()
            self.current_last_ack = None
        if self.disturbance is not None or self.varying_current is not None:
            self.current_pub = self.create_publisher(Vector3,'/stage1/current/velocity',10)
            self.current_observer = self.create_subscription(Vector3,'/stage1_sim/current_velocity_applied',
                                                             self.on_current_applied,10)
        self.joy_pub=self.create_publisher(Joy,JOY_TOPIC,20)
        self.create_subscription(Joy,JOY_TOPIC,self.on_joy,20)
        self.joys=OrderedDict()
        self.pressures=OrderedDict()
        self.joy=None
        self.last_generated_tick=0
        self.last_mode=None
        self.smoke_started=None
        self.settled_since=None
        self.settle_epoch=None
        self.hold_since=None
        self.pending_release=None
        self.demo_pair_neutral = os.environ.get('STAGE4_DEMO_PAIR_NEUTRAL') == '1'
        if self.demo_pair_neutral:
            from demo_svin2_profile import pending_pose_notice
            self.pending_pose_notice = pending_pose_notice
        self.pair_neutral_tick = None
        self.demo_pose_gap_neutral = os.environ.get('STAGE4_DEMO_POSE_GAP_NEUTRAL') == '1'
        self.pose_gap_tick = None
        if self.demo_pose_gap_neutral:
            from demo_svin2_profile import brief_pose_gap, recovered_pose_gap
            lane = json.loads((self.args.config/'render_lane.json').read_text())
            if (self.args.feedback_source!='svin2' or pace!=1. or self.demo_pair_neutral
                    or lane.get('demo_pose_gap_neutral') is not True
                    or lane.get('camera_height')!=720 or lane.get('estimator_image_height')!=720
                    or lane.get('event_pair_dispatch') is not True):
                raise ValueError('pose-gap neutral is only for the original-rate native 720p B0 estimate demo')
            self.brief_pose_gap, self.recovered_pose_gap = brief_pose_gap, recovered_pose_gap
        self.last_admitted_pose = None
        self.last_admitted_epoch = None
        self.contact=None
        for name in CONTACTS:
            self.create_subscription(Marker, CONTACT_PREFIX+name, self.on_contact, 10)

    def initialize_t5_dob(self,profile,dynamics):
        from build_hold_thrust_clock import MARKER
        from t5_applied_dob import AppliedDOB, compensated_force, config_from

        lane=json.loads((self.args.config/'render_lane.json').read_text())
        proof=json.loads((self.args.config/'thrust_clock_provenance.json').read_text())
        if (self.args.feedback_source!='truth' or profile.get('case')!='T5'
                or profile.get('variable_current',{}).get('variation')!='both'
                or not self.carry_crossflow_return or lane.get('physics_only') is not True
                or lane.get('thrust_clock_probe') is not True or proof.get('runtime_marker')!=MARKER
                or self.proportional_brake or self.limit_brake_integral):
            raise ValueError('applied DOB requires a qualified T5 headless truth comparison')
        sys.path.insert(0,str(ROOT/'stage1/bridge'))
        from wake_node import thruster_geometry
        from stonefish_ros2.msg import ThrusterState

        _,axes=thruster_geometry(self.args.config/'robot.scn')
        self.applied_dob=AppliedDOB(config_from(dynamics),axes)
        self.compensated_force=compensated_force
        self.create_subscription(ThrusterState,'/bluerov2/thrusters_state',self.on_dob_thrust,
                                 base.qos_profile_sensor_data)

    def on_dob_thrust(self,msg):
        self.applied_dob.on_force(base.stamp(msg.header.stamp),msg.header.frame_id,msg.thrust)

    def on_contact(self,msg):
        self.contact=msg.ns or 'unlabelled_contact'

    def on_current_applied(self,msg):
        if self.varying_current is not None:
            vector = (msg.x,msg.y,msg.z)
            sent = self.current_requests.pop(vector,None)
            if sent is not None:
                self.current_last_ack = self.tick
                index,stamp = sent
                self.report('variable_current_applied',velocity_ned_mps=vector,step=index,
                            request_source_ns=stamp,source_time_basis='pilot clock at matching bridge callback')
            return
        if self.disturbance_requested is None or self.disturbance_observed is not None:
            return
        target = tuple(self.disturbance['target_ned_mps'])
        if (msg.x,msg.y,msg.z) == target:
            request_ns,lock_ns = self.disturbance_requested
            self.disturbance_observed=self.tick
            self.report('disturbance_observed', velocity_ned_mps=target, lock_stamp_ns=lock_ns,
                        request_source_ns=request_ns, source_time_basis='pilot clock at matching bridge callback')

    def drive_variable_current(self):
        if self.varying_current is None:
            return True
        age = self.tick-(self.current_last_ack if self.current_last_ack is not None else self.smoke_started)
        if age>CURRENT_ACK_NS:
            self.fail('variable_current_bridge_ack_timeout')
            return False
        index = (self.tick-self.smoke_started)//self.current_period_ns
        if index>self.current_index and self.current_pub.get_subscription_count():
            self.current_index = index
            vector = self.current_velocity_at(self.varying_current,index*self.current_period_ns/base.NS)
            self.current_requests[vector] = (index,self.tick)
            if len(self.current_requests)>16:
                self.current_requests.popitem(last=False)
            self.current_pub.publish(Vector3(x=vector[0],y=vector[1],z=vector[2]))
            self.report('variable_current_requested',step=index,velocity_ned_mps=vector)
        return True

    def step_disturbance(self, planned):
        if self.disturbance is None or self.disturbance_observed is not None:
            return True
        if self.disturbance_requested is None:
            if planned.mode=='hold' and planned.translation_permitted and planned.target is not None:
                if not self.current_pub.get_subscription_count():
                    self.fail('disturbance_input_not_connected')
                    return False
                target = tuple(self.disturbance['target_ned_mps'])
                self.disturbance_requested=(self.tick,planned.target.stamp_ns)
                self.current_pub.publish(Vector3(x=target[0],y=target[1],z=target[2]))
                self.report('disturbance_requested',velocity_ned_mps=target, mode=planned.mode,
                            lock_stamp_ns=planned.target.stamp_ns)
        elif self.tick-self.disturbance_requested[0]>CURRENT_ACK_NS:
            self.fail('disturbance_bridge_ack_timeout')
            return False
        return True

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

    def report(self, name, **fields):
        if name == 'task_started' and self.args.feedback_source == 'svin2' and self.smoke_started is None:
            name = 'support_released'
        super().report(name, **fields)

    def send(self, fx=0., fy=0., fz=0., yaw=0.):
        if self.started is not None and self.smoke_started is None and self.args.feedback_source == 'svin2':
            # Never start movement during the estimator's physical release transient.
            fx, fy, yaw = 0., 0., 0.
        super().send(fx, fy, fz, yaw)

    def fail(self, reason, **fields):
        self.send()
        self.report('run_failed',reason=reason,**fields)
        self.exit_code=2

    def selected_status(self, status):
        return (status.get('feedback_source') == self.args.feedback_source
                and status.get('truth_comparison') is (self.args.feedback_source == 'truth')
                and status.get('horizontal_valid') is True
                and status.get('time_status') == 'valid')

    def admitted(self):
        sample = super().admitted()
        if sample is None:
            return None
        newest = self.health[next(reversed(self.health))]
        chosen = self.health[sample[2]]
        if (0<=self.tick-sample[2]<=self.hold.config.pose_max_age_ns
                and self.selected_status(newest) and self.selected_status(chosen)
                and chosen['clock_map_id'] == newest['clock_map_id']):
            return sample
        return None

    def alignment(self, t, epoch):
        # Only use matched valid feedback in the same epoch. Depth is the
        # last causal pressure sample, with its actual age preserved in the log.
        ticks=[ts for ts in self.health.keys() & self.odom.keys()
               if self.health[ts].get('clock_map_id')==epoch
               and self.selected_status(self.health[ts])]
        lo=max((s for s in ticks if s<=t),default=None)
        hi=min((s for s in ticks if s>=t),default=None)
        z=max((s for s in self.pressures if s<=t),default=None)
        source=self.args.feedback_source
        roundoff=SVIN2_SIM_STAMP_ROUNDOFF_NS if source=='svin2' else 0
        if (lo is None or hi is None or z is None
                or hi-lo>MAX_RELEASE_BRACKET_NS[source]+roundoff or t-z>150_000_000):
            return None,None,None
        a,b=[self.odom[s].pose.pose for s in (lo,hi)]
        off=0. if hi==lo else (t-lo)/(hi-lo)
        xy=tuple(getattr(a.position,k)+off*(getattr(b.position,k)-getattr(a.position,k)) for k in ('x','y'))
        yaw=lambda q:Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]
        ya,yb=yaw(a.orientation),yaw(b.orientation)
        return PoseSample(t,epoch,xy,self.pressures[z],wrap(ya+off*wrap(yb-ya))), t-z, (lo,hi)

    def cancel_crossflow_release(self):
        self.crossflow_release_token = None
        self.velocity.reset()
        self.z_integral=0.

    def crossflow_release_transfer(self, planned, pose, joystick):
        if not self.carry_crossflow_integral:
            return None
        token = (joystick.stamp_ns,pose.epoch)
        if (planned.reason=='awaiting_release_pose' and self.rendered_t5
                and self.last_mode=='manual'):
            # This branch still has admitted motion and causal pressure. No
            # lock target exists until the exact Joy stamp is bracketed.
            self.crossflow_release_token = token
            return 'release_wait'
        if planned.reason=='locked_on_release':
            match = (self.rendered_t5 and self.last_mode=='brake'
                     and self.crossflow_release_token==token)
            self.crossflow_release_token = None
            if self.last_mode=='manual' or match:
                return 'release'
        return None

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
        sample=self.admitted()
        depth=self.pressure
        depth_ok=bool(depth and 0<=self.tick-depth[0]<=150_000_000)
        if self.smoke_started is None:
            if self.args.feedback_source == 'truth':
                self.smoke_started=self.started
            else:
                if self.contact:
                    return self.fail('b0_contact_during_support_release',contact=self.contact)
                if self.tick-self.started>RELEASE_SETTLE_LIMIT_NS:
                    return self.fail('svin2_did_not_settle_after_support_release')
                if sample is None or not depth_ok:
                    self.settled_since=None
                    self.settle_epoch=None
                    return self.send(fz=self.z_ff if depth_ok else 0.)
                pose,_,stamp=sample
                epoch=self.health[stamp]['clock_map_id']
                if not self.in_open_b0(pose[:2],depth[1]):
                    return self.fail('b0_fixture_corridor_during_support_release')
                if self.settled_since is None or self.settle_epoch != epoch:
                    self.settled_since=self.tick
                    self.settle_epoch=epoch
                if self.tick-self.settled_since<RELEASE_SETTLE_NS:
                    return self.send(fz=self.z_ff)
                self.anchor=np.array([pose[0],pose[1],depth[1],pose[5]])
                self.smoke_started=self.tick
                self.loss=False
                self.loss_count=0
                self.z_integral=0.
                self.report('task_started',anchor=self.anchor.tolist(),post_release_settle_ns=self.tick-self.started)
        elapsed=(self.tick-self.smoke_started)/base.NS
        if self.tick-self.smoke_started>self.run_limit_ns:
            return self.fail('did_not_hold_for_10s_before_smoke_deadline')
        if not self.drive_variable_current():
            return
        if sample is None or not depth_ok:
            if getattr(self,'crossflow_release_token',None) is not None:
                self.cancel_crossflow_release()
            status=self.health[next(reversed(self.health))] if self.health else {}
            if self.pose_gap_tick is not None:
                return self.fail('pose_gap_neutral_not_recovered', latest_router_reason=status.get('reason'))
            if (self.demo_pose_gap_neutral and depth_ok and 0<=time.monotonic()-depth[2]<=.15
                    and sample is None and not self.contact and self.brief_pose_gap(
                        status,self.tick,self.last_admitted_epoch,self.last_admitted_pose,
                        self.hold.config.pose_max_age_ns)):
                self.pose_gap_tick = self.tick
                self.loss_count += 1
                self.hold_since = None
                self.hold.pause_feedback()
                self.velocity.reset()
                self.z_integral = 0.
                self.emit_joy(elapsed)
                self.send(fz=self.z_ff)
                self.report('pose_gap_neutral', old_pose_stamp_ns=self.last_admitted_pose,
                            depth_stamp_ns=depth[0], feedback_epoch=self.last_admitted_epoch,
                            wrench_frd=(0.,0.,self.z_ff,0.), latest_router_reason=status.get('reason'))
                return
            if (self.demo_pair_neutral and depth_ok and sample is None and not self.contact
                    and self.pair_neutral_tick is None
                    and self.pending_pose_notice(status, self.tick, self.last_admitted_epoch,
                        self.last_admitted_pose, status.get('source_ns') in self.odom,
                        self.hold.config.pose_max_age_ns)):
                # The status/odom ROS callbacks can straddle a timer tick.
                # No stale pose or latched wrench is applied while joining them.
                self.pair_neutral_tick = self.tick
                self.send(fz=self.z_ff)
                self.report('pair_join_neutral_cycle', pending_pose_ns=status['source_ns'])
                return
            return self.fail('unavailable_selected_feedback_or_bar30',
                             latest_router_reason=status.get('reason'),
                             latest_router_source_ns=status.get('source_ns'),
                             pressure_stamp_ns=depth[0] if depth else None)
        if self.pair_neutral_tick is not None and not 0 < self.tick-self.pair_neutral_tick <= 30_000_000:
            return self.fail('pair_join_neutral_cycle_timeout')
        self.pair_neutral_tick = None
        pose,vel,stamp=sample
        status=self.health[stamp]
        epoch=status['clock_map_id']
        token = getattr(self,'crossflow_release_token',None)
        if token is not None and token[1]!=epoch:
            self.cancel_crossflow_release()
        if self.pose_gap_tick is not None:
            next_joy=next(reversed(self.joys.values()),None)
            cfg=self.hold.config
            if (self.contact or not 0<=time.monotonic()-depth[2]<=.15 or next_joy is None
                    or next_joy.stamp_ns<self.pose_gap_tick
                    or not fresh(next_joy.stamp_ns,self.tick,cfg.input_max_age_ns)
                    or not self.recovered_pose_gap(status,self.tick,self.pose_gap_tick,
                        self.last_admitted_epoch,self.last_admitted_pose,stamp,cfg.pose_max_age_ns,
                        MAX_RELEASE_BRACKET_NS['svin2'])):
                return self.fail('pose_gap_neutral_not_recovered', newest_pose_stamp_ns=stamp)
            pause=self.tick-self.pose_gap_tick
            self.recovery_count += 1
            self.paused_ns += pause
            self.report('pose_gap_recovered', new_pose_stamp_ns=stamp, old_pose_stamp_ns=self.last_admitted_pose,
                        feedback_epoch=epoch, pause_ns=pause, joy_stamp_ns=next_joy.stamp_ns)
            self.pose_gap_tick = None
        self.emit_joy(elapsed)
        self.last_admitted_pose, self.last_admitted_epoch = stamp, epoch
        p=PoseSample(stamp,epoch,tuple(pose[:2]),depth[1],pose[5])
        v=VelocitySample(stamp,epoch,world_xy(pose[5],vel[:2]))

        if self.contact:
            return self.fail('fixture_contact', contact=self.contact)
        if not self.in_open_b0(p.ne_m,p.depth_m):
            return self.fail('fixture_corridor', ne_m=p.ne_m, depth_m=p.depth_m,
                             east_limit_m=self.fixture_east_limit)
        if self.args.feedback_source == 'svin2':
            next_joy=next(reversed(self.joys.values()),None)
            if next_joy is None:
                return self.send(fz=self.z_ff)
            cfg=self.hold.config
            if not fresh(next_joy.stamp_ns,self.tick,cfg.input_max_age_ns):
                return self.fail('invalid_or_stale_joystick')
            pressed=lambda j: any(abs(axis)>cfg.joystick_deadzone for axis in j.axes)
            if pressed(next_joy):
                if getattr(self,'crossflow_release_token',None) is not None:
                    self.cancel_crossflow_release()
                self.pending_release=None
            elif self.joy is not None and pressed(self.joy) and self.pending_release is None:
                # Keep the first centre edge, even if more centred packets arrive.
                self.pending_release=next((j for j in self.joys.values()
                                           if j.stamp_ns>self.joy.stamp_ns and not pressed(j)),None)
            if self.pending_release is not None:
                trigger=self.pending_release
                if not fresh(trigger.stamp_ns,self.tick,cfg.input_max_age_ns):
                    return self.fail('release_pose_not_aligned_before_input_expiry',
                                     release_joy_stamp_ns=trigger.stamp_ns,latest_pose_stamp_ns=stamp)
                edge,pressure_age,bracket=self.alignment(trigger.stamp_ns,epoch)
                if edge is None:
                    preserve_sway = (self.rendered_t5 and self.carry_crossflow_integral
                                     and self.last_mode=='manual')
                    if self.last_mode!='brake' and not preserve_sway:
                        self.velocity.reset()
                        self.z_integral=0.
                    # Centre already arrived. Brake on the still-admitted velocity
                    # immediately, but never invent or extrapolate a lock point.
                    return self.apply(HoldCommand('brake','awaiting_release_pose',
                                                  reset_integrators=preserve_sway),pose,vel,p,v,dt,
                                      depth,trigger,None,None)
                self.joy=trigger
                self.pending_release=None
            else:
                self.joy=next_joy
                edge=pressure_age=bracket=None
        else:
            # Preserve the original dense truth comparison behaviour.
            upcoming=min((s for s in self.joys if s<=stamp and
                          (self.joy is None or s>self.joy.stamp_ns)),default=None)
            if upcoming is not None:
                self.joy=self.joys[upcoming]
            if self.joy is None:
                return self.send(fz=self.z_ff)
            edge,pressure_age,bracket=self.alignment(self.joy.stamp_ns,epoch)
        planned=self.hold.step(self.tick,self.joy,p,v,enabled=True,trigger_pose=edge,
            can_move=lambda d:self.in_open_b0(np.asarray(p.ne_m)+.65*np.array(d),p.depth_m))
        if planned.reason not in {'locked_on_release','braking','returning','holding','rebrake',
                                   'return_direction_restricted','manual','no_fresh_release_edge'}:
            return self.fail(planned.reason)
        return self.apply(planned,pose,vel,p,v,dt,depth,self.joy,pressure_age,bracket)

    def apply(self, planned, pose, vel, p, v, dt, depth, joy, pressure_age, bracket):
        speed=(NOMINAL_PUSH_SPEED_MPS*planned.manual_axes[0],0.) if planned.mode=='manual' and planned.manual_axes else world_xy(-pose[5],planned.velocity_ne_mps)
        reset=planned.reset_integrators or (self.last_mode=='brake' and planned.mode in ('return','hold'))
        if reset:
            release_stage = self.crossflow_release_transfer(planned,p,joy)
            carry_return = (self.carry_crossflow_return and self.last_mode=='brake'
                            and planned.mode=='return' and planned.translation_permitted
                            and abs(speed[1])<=self.hold.config.return_accel_mps2*CONTROL_INTERVAL_S)
            carry = bool(release_stage or carry_return)
            reset_velocity_integrators(self.velocity,carry_sway=carry)
            if carry:
                self.report('crossflow_integral_carried',sway_integral=float(self.velocity.integral[1]),
                            transition='return' if carry_return else release_stage)
            self.z_integral=0.
        self.last_mode=planned.mode
        heading=planned.target.yaw_rad if planned.target else self.anchor[3]
        z_ref=planned.target.depth_m if planned.target else self.anchor[2]
        tau,debug=self.velocity.compute_control(
            np.array((0.,0.,0.,heading)),pose,vel,dt,np.array((*speed,0.,0.)))
        if self.proportional_brake and planned.mode=='brake':
            tau[:2]=horizontal_brake_force(vel[:2],self.brake_kp,self.brake_force_limit)
        elif self.limit_brake_integral and planned.mode=='brake':
            cfg=self.hold.config
            tau[:2]=brake_force_with_near_zero_guard(
                vel[:2],tau[:2],self.brake_kp,self.brake_force_limit,cfg.brake_exit_mps,cfg.rebrake_mps)
        dob_fields={}
        if self.applied_dob is not None:
            result=self.applied_dob.update(self.tick,v,pose[5])
            compensation=self.compensated_force(planned,debug,result,self.applied_dob.qualified(v.stamp_ns),
                                                pose[5],self.brake_force_limit)
            dob_fields=dict(applied_dob_status=result.status,applied_dob_active=compensation is not None,
                            applied_dob_disturbance_ne_n=result.disturbance_ne_n)
            if compensation is not None:
                tau[:2]=compensation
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
                    reset_integrators=reset, pose_stamp_ns=p.stamp_ns,joy_stamp_ns=joy.stamp_ns,
                    feedback_epoch=p.epoch, depth_stamp_ns=depth[0],
                    lock_pose_bracket_ns=bracket if planned.reason=='locked_on_release' else None,
                    pressure_age_ns_at_release=pressure_age if planned.reason=='locked_on_release' else None,
                    filtered_speed_mps=planned.filtered_speed_mps,velocity_reference_body_mps=speed,
                    depth_m=depth[1],yaw_rad=pose[5],
                    wrench_frd=command,translation_permitted=planned.translation_permitted,**dob_fields)
        if planned.mode=='hold' and planned.translation_permitted:
            if self.hold_since is None:
                self.hold_since=self.tick
        else:
            self.hold_since=None
        if not self.step_disturbance(planned):
            return
        observation_begin = self.hold_since
        if self.disturbance is not None:
            observation_begin = (max(self.hold_since,self.disturbance_observed)
                                 if self.hold_since is not None and self.disturbance_observed is not None else None)
        if observation_begin is not None and self.tick-observation_begin>=self.hold_ns:
            self.finished=self.tick
            self.report('task_finished',loss_count=self.loss_count,recovery_count=self.recovery_count,
                        task_reference_completed=True,paused_ns=self.paused_ns)

    def in_open_b0(self, ne, depth):
        # Surveyed simulation corridor for this fixture only, not live sensing.
        # The B1 physics probe has more surveyed lateral room for cross-current.
        d=np.asarray(ne)-self.anchor[:2]
        x,y=world_xy(-self.anchor[3],d)
        return -.45<=x<=1.85 and abs(y)<=self.fixture_east_limit and 2.12<=depth<=2.93


if __name__=='__main__':
    if os.environ.get('STAGE4_B0_HOLD_SMOKE')!='1':
        raise SystemExit('use only the isolated B0 hold-smoke wrapper')
    base.Pilot=HoldSmoke
    raise SystemExit(base.main())
