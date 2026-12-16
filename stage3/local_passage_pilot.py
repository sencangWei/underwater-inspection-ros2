"""Isolated short B0 gate test. Retain pilot attitude, depth and loss handling."""
import json
import time
import numpy as np
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from local_passage import gate, choose_step
from rolling_motion import world_xy, admissible_motion, velocity_wrench
from pillar_corner_ranges import TOPICS, nearest
from local_mapping_odom import source_ns


def horizontal_force(yaw, velocity, delta, reason, hold):
    if hold and reason=='AT_GOAL':
        # A persistent low-speed bias must not create continuous reverse force.
        speed=np.linalg.norm(velocity)
        damped=velocity*max(0.,1.-.012/max(speed,1e-9))
        return velocity_wrench(yaw,damped,delta)
    return velocity_wrench(yaw,velocity,delta,brake=reason!='GO')


def clearance_brake_velocity(row, velocity, now, epoch):
    """Only for DWB_CLEARANCE after gate has checked the current map and pose."""
    dwb=row.get('dwb',{})
    rate=dwb.get('range_rate')
    if (row.get('face_lost') is False and dwb.get('servo') and dwb.get('known_launch')
            and row.get('epoch')==epoch and epoch
            and 0<=now-row['stamp']<=500_000_000 and 0<=now-dwb['tick']<=500_000_000
            and isinstance(rate,(int,float)) and np.isfinite(rate) and abs(rate)<=.06):
        return np.array([rate,velocity[1]])
    return velocity[:2]


def budget_brake_velocity(row, velocity, now, epoch):
    """Budget exhaustion has no new DWB tick. Check the acoustic stamp directly."""
    rate=row.get('face_rate')
    if (row.get('dwb',{}).get('status')=='BUDGET_END'
            and row.get('face_lost') is False and epoch and row.get('epoch')==epoch
            and 0<=now-row['stamp']<=500_000_000
            and isinstance(rate,(int,float)) and np.isfinite(rate) and abs(rate)<=.06):
        return np.array([rate,velocity[1]])
    return velocity[:2]


def revisit_angle(seconds):
    # A 16 s round trip repeats the first arc after the reference has aged.
    return float(np.interp(seconds,[0,4,12,20,24],[0,.13,-.13,.13,0]))


class ProbeArrival:
    """Task completion is independent of the brake command. Never authorizes thrust."""
    def __init__(self):
        self.start = self.last = self.epoch = None

    def update(self, now, epoch, reason, distance, speed):
        if (not epoch or reason not in ('AT_GOAL', 'BRAKE', 'DWB_BUDGET_END')
                or not 0 <= distance < .055 or not 0 <= speed < .005):
            self.start = self.last = self.epoch = None
            return 'NOT_SETTLED'
        if self.epoch != epoch or self.last is None or not 0 <= now-self.last <= 250_000_000:
            self.start = now
        self.last, self.epoch = now, epoch
        return 'AT_GOAL' if now-self.start >= 2_000_000_000 else 'SETTLING'


def configure(node, run):
    if (run/'config_snapshot/control-imu-prediction').exists():
        from control_prediction import configure_prediction
        configure_prediction(node, yaw_scan=(run/'config_snapshot/fls-revisit').exists())
    bias=None
    if (run/'config_snapshot/b0_velocity_bias').is_file():
        from dwb_shadow.face_flow import VelocityBias
        bias=VelocityBias()
    arrival = ProbeArrival() if bias and (run/'config_snapshot/b0_rolling_probe').is_file() else None
    previous_arrival = None
    corners={}
    plan_file=run/'local_plan.json'
    original=node.position.compute_control
    native=(run/'config_snapshot/dwb_probe').is_file()
    marker=run/'config_snapshot/b0_scan_side'
    side=marker.read_text() if marker.exists() else None
    if side is not None and (native or side not in ('port','starboard')):
        raise ValueError('invalid isolated scan configuration')
    probe=None
    if (run/'config_snapshot/b0_scan_probe').is_file():
        if not side:
            raise ValueError('post-turn probe needs isolated side scan')
        from dwb_shadow.scan_probe import ScanProbe, SPEED, TerminalBrake
        probe=ScanProbe()
        terminal_brake=TerminalBrake()
    revisit=(run/'config_snapshot/fls-revisit').exists()
    if revisit and (not side or probe):
        raise ValueError('revisit is a yaw-only test')
    sweep_time=0.
    scan_angle=0.
    previous=None
    last_report=0

    def scan(msg, key):
        try:
            stamp=source_ns(msg.header.stamp)
            if stamp>corners.get(key,(0,None))[0]:
                corners[key]=(stamp,nearest(msg,key))
        except ValueError:
            corners.pop(key,None)

    for key,topic in TOPICS.items():
        node.create_subscription(LaserScan,topic,lambda msg,k=key: scan(msg,k),qos_profile_sensor_data)

    def controlled(target, pose, velocity, dt):
        nonlocal previous,last_report,scan_angle,sweep_time,previous_arrival
        estimate=node.admitted()
        reason='NO_MAP'
        hold=False
        reference_vel=velocity[:2]
        delta=np.zeros(2)
        stamp=0
        if estimate is not None:
            current,vel,tick=estimate
            speed=float(np.linalg.norm(vel[:2]))
            epoch=node.health[tick].get('clock_map_id')
            try:
                if bias:
                    row=json.loads(plan_file.read_text())
                if (bias and abs(current[5])<.05 and admissible_motion(current[3:6],vel)):
                    vel=bias.correct(node.tick,epoch,vel,row)
                    speed=float(np.linalg.norm(vel[:2]))
                    reference_vel=vel[:2]
                if native:
                    tmp=run/'dwb_state.tmp'
                    tmp.write_text(json.dumps(dict(tick=int(tick),epoch=epoch,xyz=current[:3].tolist(),
                                                    yaw=float(current[5]),vel=vel[:2].tolist()),allow_nan=False))
                    tmp.replace(run/'dwb_state.json')
                if not bias:
                    row=json.loads(plan_file.read_text())
                if native!=('dwb' in row):
                    raise ValueError('planner mismatch')
                if row.get('dwb',{}).get('probe') and not (run/'config_snapshot/b0_blind_probe').is_file():
                    raise ValueError('unexpected exploration mode')
                stamp=row['stamp']
                position=current[:3]*[1,-1,-1]+np.asarray(row['shift'])
                reason=gate(row,node.tick,epoch,position,speed,corners,yaw=current[5],scan_side=side)
                hold=native and reason=='AT_GOAL' and (run/'config_snapshot/declared_launch_box.json').is_file()
                if reason=='GO' or hold:
                    if not admissible_motion(current[3:6],vel):
                        reason='MOTION'
                    elif (not node.pressure or not 0<=node.tick-node.pressure[0]<=300_000_000
                          or time.monotonic()-node.pressure[2]>.5):
                        reason='DEPTH'
                    else:
                        if native:
                            delta=np.asarray(row['dwb']['v_ne'])
                            delta=delta*min(1.,row['dwb']['cap']/max(1e-9,np.linalg.norm(delta)))
                        else:
                            delta=choose_step(row,corners,speed)
                        if native and row['dwb'].get('servo'):
                            rate=row['dwb']['range_rate']
                            if not np.isfinite(rate) or abs(rate)>.06:
                                raise ValueError('invalid profile feedback')
                            reference_vel=velocity[:2].copy()
                            reference_vel[0]=rate
                        drift=world_xy(current[5],vel[:2])
                        if not hold and (np.any((delta==0)&(abs(drift)>.01)) or drift@delta<-.001):
                            reason='TURN_BRAKE'
            except FileNotFoundError:
                pass
            except (OSError,KeyError,TypeError,ValueError,IndexError):
                reason='INVALID_MAP'
        if side:
            target=target.copy()
            if reason=='SCAN':
                if (not node.pressure or not 0<=node.tick-node.pressure[0]<=300_000_000
                        or time.monotonic()-node.pressure[2]>.5):
                    reason='DEPTH'
                elif (not np.isfinite([*current,*vel]).all() or max(abs(current[3:5]))>.10
                        or abs(vel[5])>.16 or abs(current[2]-target[2])>.10):
                    reason='SCAN_MOTION'
                else:
                    step=min(.1,max(0.,dt))
                    sweep_time+=step
                    scan_angle=revisit_angle(sweep_time) if revisit else min(np.deg2rad(80.),scan_angle+.075*step)
            if reason!='SCAN':
                target[3]=pose[5]
            else:
                target[3]+=scan_angle*(1 if side=='starboard' else -1)
                if probe and scan_angle>=np.deg2rad(80.):
                    try:
                        reason=probe.decide(row,node.tick,current,vel,target[3],corners)
                        if reason=='GO':
                            delta=world_xy(current[5],[SPEED,0.])
                    except (KeyError,ValueError,TypeError,IndexError):
                        reason='INVALID_MAP'
        tau,info=original(target,pose,velocity,dt)
        if (bias and reason=='DWB_FLOW_STALE' and row.get('epoch')==epoch and epoch
                and not row.get('face_lost') and 0<=node.tick-row['stamp']<=500_000_000
                and row.get('face_rate') is not None and abs(row['face_rate'])<=.06):
            reference_vel=np.array([row['face_rate'],velocity[1]])
        elif native and reason=='DWB_CLEARANCE':
            reference_vel=clearance_brake_velocity(row,velocity,node.tick,epoch)
        elif native and reason=='DWB_BUDGET_END':
            reference_vel=budget_brake_velocity(row,velocity,node.tick,epoch)
        elif not bias and reason not in ('GO','AT_GOAL'):
            reference_vel=velocity[:2]
        tau[:2]=horizontal_force(pose[5],reference_vel,delta,reason,hold)
        if probe and reason=='PROBE_END':
            tau[:2]=terminal_brake.apply(tau[:2],reference_vel,dt)
        goal_state = None
        if arrival is not None:
            distance = float('inf')
            measured = float('inf')
            if (estimate is not None and reason in ('AT_GOAL','BRAKE','DWB_BUDGET_END')
                    and 0 <= node.tick-stamp <= 500_000_000 and row.get('face_lost') is False
                    and row.get('flow_confirmed') and node.pressure
                    and 0 <= node.tick-node.pressure[0] <= 300_000_000 and time.monotonic()-node.pressure[2] <= .5):
                distance = float(np.linalg.norm(np.asarray(row['goal'])-position))
                measured = float(np.linalg.norm(reference_vel))
            goal_state = arrival.update(node.tick, epoch if estimate is not None else None,
                                        reason, distance, measured)
        if previous!=reason or goal_state!=previous_arrival or node.tick-last_report>=250_000_000:
            previous_arrival = goal_state
            node.report('local_gate',decision=reason,goal_state=goal_state,map_stamp=stamp,corners=len(corners),
                        brake_remaining_newton_seconds=terminal_brake.remaining if probe else None,
                        yaw=float(pose[5]),yaw_target=float(target[3]) if side else None,
                        feedback_xy=reference_vel.tolist(),requested_ne=delta.tolist(),xy_force=tau[:2].tolist(),pose=pose[:2].tolist())
            previous=reason
            last_report=node.tick
        return tau,info

    node.position.compute_control=controlled
