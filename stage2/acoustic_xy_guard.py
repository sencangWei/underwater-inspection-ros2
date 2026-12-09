"""Opt-in shadow ROS estimate. Delayed sonar can correct horizontal drift, never IMU states."""

from bisect import bisect_left
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import argparse
import json
import math
import os
from pathlib import Path
import signal

import numpy as np

NS = 1_000_000_000
ODOM = "/stage2_vio/okvis_odometry"
RELATIVE = "/stage2_acoustic/relative_xy"
XY_ODOM = "/stage2_diagnostic/xy_guard_odom"
XY_HEALTH = "/stage2_diagnostic/xy_guard_health"
NODE = "stage2_xy_guard"
HISTORY_NS = 10*NS
FRESH_NS = 6_500_000_000     # Existing native acoustic diagnostic freshness policy.
ANCHOR_BRACKET_NS = 250_000_000  # Existing relative factor interpolation limit.
MAX_WIRE_WAIT_NS = NS
MAX_CLOCK_LEAD_NS = 200_000_000
SIGMA_XY_M = .08             # Existing diagnostic sonar position scale (not calibrated).
SIGMA_V_MPS = .03            # Conservative scale for a planar drift velocity, not IMU bias.
INNOVATION_GATE_SIGMA = 3.0
MAX_CORRECTION_MPS = .05
RAMP_S = .5


@dataclass(frozen=True)
class Pair:
    reference: int
    moving: int
    available: int
    first: int
    last: int
    body_xy: np.ndarray


def parse_pair(wire):
    ref,mov,avail,first,last,x,y=wire.split()
    ref,mov,avail,first,last=map(int,(ref,mov,avail,first,last))
    xy=np.array([float(x),float(y)])
    if not (0<first<=ref<mov<=last<=avail<1<<62 and np.isfinite(xy).all()):
        raise ValueError("invalid or noncausal sonar pair")
    return Pair(ref,mov,avail,first,last,xy)


def heading(q):
    x,y,z,w=np.asarray(q,dtype=float)
    n=x*x+y*y+z*z+w*w
    if not math.isfinite(n) or n<1e-9:
        raise ValueError("invalid quaternion")
    f=np.array([1-2*(y*y+z*z)/n,2*(x*y+w*z)/n])
    if np.linalg.norm(f)<.2:
        raise ValueError("forward heading is ill-conditioned in the horizontal plane")
    return f/np.linalg.norm(f)


class XYGuard:
    def __init__(self,report):
        self.report=report
        self.history=deque(maxlen=256)
        self.pending=deque(maxlen=32)
        self.last_support=0
        self.last_update_ns=None
        self.last_moving=None
        self.offset=np.zeros(2)
        self.correction_v=np.zeros(2)
        self.target_v=np.zeros(2)
        self.accepted=0

    def enqueue(self,wire,receipt):
        try:
            p=parse_pair(wire)
            if not 0<receipt<1<<62 or p.available-receipt>MAX_CLOCK_LEAD_NS:
                raise ValueError("sonar wire arrived before source evidence or clock")
            tail_support=self.pending[-1][0].last if self.pending else self.last_support
            if p.first<=tail_support:
                raise ValueError("duplicate or overlapping acoustic source support")
            if len(self.pending)>=self.pending.maxlen:
                raise ValueError("acoustic pending queue full")
        except ValueError as e:
            self.report("rejected",reason=str(e),receipt_ns=receipt)
            return
        self.pending.append((p,receipt))
        self.report("queued",reference_ns=p.reference,moving_ns=p.moving,available_ns=p.available,
                    support_first_ns=p.first,support_last_ns=p.last,receipt_ns=receipt,wire=wire)

    def at(self,t):
        rows=list(self.history)
        ticks=[v[0] for v in rows]
        i=bisect_left(ticks,t)
        if i<len(rows) and ticks[i]==t:
            return rows[i][1],rows[i][2]
        if i==0 or i==len(rows) or ticks[i]-ticks[i-1]>ANCHOR_BRACKET_NS:
            raise ValueError("no causal raw odometry bracket")
        fraction=(t-ticks[i-1])/(ticks[i]-ticks[i-1])
        xy,f=[(1-fraction)*a+fraction*b for a,b in zip(rows[i-1][1:],rows[i][1:])]
        norm=np.linalg.norm(f)
        if norm<.2:
            raise ValueError("ambiguous interpolated horizontal heading")
        return xy,f/norm

    def accept(self,p,receipt,t):
        why=None
        if t-p.available>MAX_WIRE_WAIT_NS or t-p.moving>FRESH_NS:
            why="measurement expired before a raw odometry state"
        else:
            try:
                start,f=self.at(p.reference)
                stop,_=self.at(p.moving)
            except ValueError as e:
                why=str(e)
        if why:
            self.report("rejected",reason=why,reference_ns=p.reference,moving_ns=p.moving,source_ns=t)
            return
        right=np.array([f[1],-f[0]])
        innovation=p.body_xy[0]*f+p.body_xy[1]*right-(stop-start)
        dt=(p.moving-p.reference)/NS
        variance=SIGMA_XY_M**2+dt**2*SIGMA_V_MPS**2
        update=SIGMA_V_MPS**2*dt/variance*innovation
        if np.linalg.norm(innovation)>INNOVATION_GATE_SIGMA*math.sqrt(variance) or np.linalg.norm(update)>MAX_CORRECTION_MPS:
            self.report("rejected",reason="outside horizontal innovation or correction bound",
                        reference_ns=p.reference,moving_ns=p.moving,source_ns=t,innovation_world_m=innovation.tolist())
            return
        # The likelihood is a relative displacement over dt, not an absolute pose.
        # The update estimates only an additive XY velocity correction. The same
        # two readings are not also applied as a position jump or an IMU update.
        self.target_v=update
        self.last_moving=p.moving
        self.accepted+=1
        self.report("accepted",reference_ns=p.reference,moving_ns=p.moving,available_ns=p.available,
                    receipt_ns=receipt,source_ns=t,innovation_world_m=innovation.tolist(),
                    target_correction_world_mps=update.tolist())

    def integrate(self,dt):
        u=-math.expm1(-dt/RAMP_S)
        d=self.correction_v-self.target_v
        self.offset+=self.target_v*dt+d*RAMP_S*u
        self.correction_v-=d*u

    def step(self,t,xy,f):
        if self.last_update_ns is not None:
            if t<=self.last_update_ns:
                raise ValueError("raw odometry regressed or repeated")
            expire=self.last_moving+FRESH_NS if self.last_moving else 0
            cursor=self.last_update_ns
            if t>expire:
                if cursor<expire:
                    self.integrate((expire-cursor)/NS)
                    cursor=expire
                self.target_v.fill(0)
            self.integrate((t-cursor)/NS)
        self.last_update_ns=t
        self.history.append((t,np.asarray(xy,dtype=float),np.asarray(f,dtype=float)))
        while len(self.history)>1 and self.history[1][0]<t-HISTORY_NS:
            self.history.popleft()
        while self.pending and max(self.pending[0][0].available,self.pending[0][1])<=t:
            pair,receipt=self.pending.popleft()
            self.last_support=pair.last
            self.accept(pair,receipt,t)
        age=t-self.last_moving if self.last_moving is not None else None
        status="no_acoustic_update" if age is None else "acoustic_recent" if age<=FRESH_NS else "inertial_degraded"
        return self.offset.copy(),self.correction_v.copy(),dict(source_ns=t,status=status,
            last_moving_ns=self.last_moving,acoustic_age_ns=age,accepted=self.accepted,
            horizontal_control_valid=False,uncertainty_calibrated=False)


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    def ns(stamp):
        return stamp.sec*NS+stamp.nanosec

    class GuardNode(Node):
        def __init__(self,log,relative_topic):
            super().__init__(NODE)
            self.log=log
            self.clock=0
            self.core=XYGuard(self.report)
            self.out=self.create_publisher(Odometry,XY_ODOM,10)
            self.health=self.create_publisher(String,XY_HEALTH,10)
            qos=QoSProfile(depth=256,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Clock,"/clock",self.on_clock,qos)
            self.create_subscription(Odometry,ODOM,self.on_odom,qos)
            self.create_subscription(String,relative_topic,lambda msg:self.core.enqueue(msg.data,self.clock),32)
            self.report("configured",inputs=[ODOM,relative_topic,"/clock"],gain=dict(sigma_xy_m=SIGMA_XY_M,
                sigma_drift_mps=SIGMA_V_MPS,innovation_gate_sigma=INNOVATION_GATE_SIGMA,
                max_correction_mps=MAX_CORRECTION_MPS,ramp_s=RAMP_S,fresh_ns=FRESH_NS))

        def on_clock(self,msg):
            t=ns(msg.clock)
            if t<self.clock:
                raise RuntimeError("source clock regressed during guarded replay")
            self.clock=t

        def report(self,event,**data):
            self.log.write(json.dumps(dict(event=event,**data),allow_nan=False)+"\n")

        def on_odom(self,msg):
            if (msg.header.frame_id,msg.child_frame_id)!=("world","world"):
                raise RuntimeError("unexpected native odometry position or velocity frame")
            p,q,v=msg.pose.pose.position,msg.pose.pose.orientation,msg.twist.twist.linear
            t=ns(msg.header.stamp)
            qu=(q.x,q.y,q.z,q.w)
            offset,velocity,health=self.core.step(t,[p.x,p.y],heading(qu))
            corrected=deepcopy(msg)
            corrected.pose.pose.position.x+=float(offset[0])
            corrected.pose.pose.position.y+=float(offset[1])
            corrected.twist.twist.linear.x+=float(velocity[0])
            corrected.twist.twist.linear.y+=float(velocity[1])
            self.out.publish(corrected)
            self.health.publish(String(data=json.dumps(health,allow_nan=False)))
            self.report("output",offset_world_m=offset.tolist(),correction_world_mps=velocity.tolist(),
                        raw_xyz=[p.x,p.y,p.z],raw_quaternion=list(qu),raw_velocity=[v.x,v.y,v.z],**health)

    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("trace",type=Path)
    cli.add_argument("--relative-topic",default=RELATIVE)
    a=cli.parse_args()
    domain=os.environ.get("ROS_DOMAIN_ID","")
    if (os.environ.get("STAGE2_ACOUSTIC_NATIVE")!="1" or os.environ.get("ROS_LOCALHOST_ONLY")!="1"
            or not domain.isdigit() or not 1<=int(domain)<=232 or int(domain)==73):
        cli.error("this output is isolated diagnostic ROS only")
    rclpy.init(args=[])
    stop=False

    def halt(*_):
        nonlocal stop
        stop=True

    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    with a.trace.open("x",buffering=1) as trace:
        node=GuardNode(trace,a.relative_topic)
        try:
            while not stop and rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.04)
        finally:
            node.report("shutdown",accepted=node.core.accepted,pending=len(node.core.pending))
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=="__main__":
    main()
