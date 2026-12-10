"""Measure the fixed B0 truth-feedback to measured thrust step in isolated ROS 2."""

import argparse
from collections import deque
import csv
import json
import os
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as ET

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'stage1/bridge'))
from wake_node import thruster_geometry


def stamp_ns(value):
    return value.sec*1_000_000_000+value.nanosec


def analyze(rows, steps, n):
    measurements=[]
    for i,(request,feedback_age,allocation,sign) in enumerate(steps):
        rows_i=[(t,sign*f) for t,f in rows if request<=t<request+1.5]
        steady=[f for t,f in rows_i if t>=request+1.1]
        if len(steady)<8 or not np.isfinite(steady).all() or np.median(steady)<1:
            raise ValueError('not enough settled measurements for push step')
        ceiling=float(np.median(steady))
        crossing=lambda frac:next((t-request for t,f in rows_i if f>=frac*ceiling),None)
        early, tau=crossing(.10),crossing(1-np.exp(-1))
        if early is None or tau is None:
            raise ValueError('did not establish expected thrust sign')
        measurements.append(dict(step=i+1,requested_surge_n=n*sign,plateau_n=sign*ceiling,
                                 route_odom_age_s_at_wrench=feedback_age,
                                 wrench_to_pwm_cb_s=allocation,wrench_to_10pct_thrust_s=early,
                                 wrench_to_63pct_thrust_s=tau))
    return dict(steps=measurements)


def main():
    import rclpy
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Float64MultiArray, String
    from stonefish_ros2.msg import ThrusterState

    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    robot=ET.parse(args.fixture/'robot.scn')
    if (os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('ROS_DOMAIN_ID')!='206'
            or robot.find('.//robot').get('fixed')!='true'):
        parser.error('requires the fixed B0 diagnostic and isolated ROS domain 206')
    _,axes=thruster_geometry(args.fixture/'robot.scn')
    if axes.shape!=(8,3):
        parser.error('requires the eight-thruster B0 layout')
    rclpy.init(args=[])
    node=Node('stage4_hold_actuation_preflight')
    command=node.create_publisher(WrenchStamped,'/bluerov2/thruster_manager/input_stamped',10)
    state={}
    accepted=deque(maxlen=64)
    poses=deque(maxlen=64)
    samples=[]
    pwm=[]
    steps=[]
    def clock_cb(msg):
        state['clock']=stamp_ns(msg.clock)
    def status_cb(msg):
        s=json.loads(msg.data)
        if (s.get('feedback_source')=='truth' and s.get('truth_comparison') is True
                and s.get('time_status')=='valid' and s.get('odometry_published') is True):
            accepted.append(s['source_ns'])
    def pose_cb(msg):
        k=stamp_ns(msg.header.stamp)
        if msg.header.frame_id=='local_ned':
            poses.append((k,msg))
    def thrust_cb(msg):
        samples.append((time.monotonic(),float(np.dot(msg.thrust[:4],axes[:4,0]))))
    def pwm_cb(msg):
        pwm.append((time.monotonic(),tuple(msg.data)))
    node.create_subscription(Clock,'/clock',clock_cb,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/stage2/feedback/odometry',pose_cb,qos_profile_sensor_data)
    node.create_subscription(String,'/stage2/feedback/status',status_cb,16)
    node.create_subscription(Float64MultiArray,'/bluerov2/setpoint/pwm',pwm_cb,qos_profile_sensor_data)
    node.create_subscription(ThrusterState,'/bluerov2/thrusters_state',thrust_cb,qos_profile_sensor_data)
    def current_feedback():
        tick=state.get('clock',0)
        for k,msg in reversed(poses):
            if 0<=tick-k<=250_000_000 and k in accepted:
                v=msg.twist.twist.linear
                if np.linalg.norm([v.x,v.y,v.z])>1e-4:
                    raise RuntimeError('fixed fixture moved')
                return tick-k
        return None
    def send(force):
        m=WrenchStamped()
        t=state['clock']
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(t,10**9)
        m.header.frame_id='bluerov2/base_link'
        m.wrench.force.x=float(force)
        command.publish(m)
    def transmit(force, duration):
        first=None
        age=None
        end=time.monotonic()+duration
        due=0.
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.005)
            now=time.monotonic()
            if now>=due:
                a=current_feedback()
                if a is None:
                    send(0.)
                    raise RuntimeError('missing a fresh admitted truth sample')
                send(force)
                if first is None:
                    first=now
                    age=a/1e9
                due=now+.02
        return first,age
    try:
        deadline=time.monotonic()+12.
        while time.monotonic()<deadline and not (samples and command.get_subscription_count()
                                                  and current_feedback() is not None):
            rclpy.spin_once(node,timeout_sec=.02)
        if not (samples and command.get_subscription_count() and current_feedback() is not None):
            raise RuntimeError('missing isolated truth, physics or allocator graph')
        for sign in (1.,-1.,1.,-1.):
            transmit(0.,.9)
            first,age=transmit(20.*sign,1.55)
            allocation=next((t-first for t,values in pwm if first<=t<first+1. and
                             len(values)==8 and sign*sum(values[:4])>.05),None)
            if allocation is None:
                raise RuntimeError('no allocator response')
            steps.append((first,age,allocation,sign))
        transmit(0.,.5)
    finally:
        if state.get('clock'):
            send(0.)
        node.destroy_node()
        rclpy.try_shutdown()
        with (args.output/'actuation.csv').open('x',newline='') as stream:
            csvw=csv.writer(stream)
            csvw.writerow(('kind','receive_monotonic_s','values'))
            csvw.writerows([('measured_surge',t,f) for t,f in samples])
            csvw.writerows([('pwm',t,json.dumps(values)) for t,values in pwm])
            csvw.writerows([('wrench_edge',t,json.dumps([age,alloc,20*sign]))
                            for t,age,alloc,sign in steps])
    report=analyze(samples,steps,20.)
    report.update(case='B0',feedback_source='truth',scope='fixed-rig actuation preflight, not hand-release or controller matrix',
                  interval_definition='single-process wall monotonic wrench send to callback/force thresholds; admitted odom age is separate source clock, never summed')
    (args.output/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
