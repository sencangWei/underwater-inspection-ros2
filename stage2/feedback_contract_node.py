"""ROS 2 adapter for the formal isolated Stage 2 feedback topics."""

import argparse
import json
import os
from pathlib import Path
import signal
from time import monotonic_ns

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock as TimerClock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import String
from std_srvs.srv import SetBool

from feedback_contract import (DEPTH_PRESSURE, FEEDBACK_ODOM, FEEDBACK_STATUS, MODES,
                               SOURCE_ODOM, SOURCE_PRESSURE, SOURCE_STATUS, SVIN2_PRESSURE,
                               FeedbackContract, RawOdom, RawPressure)


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000 + stamp.nanosec


def ros_stamp(header, time_ns):
    header.stamp.sec,header.stamp.nanosec = divmod(time_ns,1_000_000_000)


def xyz(value):
    return value.x,value.y,value.z


def to_raw(message):
    p,v,w = message.pose.pose.position,message.twist.twist.linear,message.twist.twist.angular
    q = message.pose.pose.orientation
    return RawOdom(stamp_ns(message.header.stamp),message.header.frame_id,message.child_frame_id,
                   xyz(p),(q.x,q.y,q.z,q.w),xyz(v),xyz(w),tuple(message.pose.covariance),tuple(message.twist.covariance))


def ros_odom(sample):
    message = Odometry()
    message.header.frame_id,message.child_frame_id = sample.frame_id,sample.child_frame_id
    ros_stamp(message.header,sample.stamp_ns)
    p,q = message.pose.pose.position,message.pose.pose.orientation
    p.x,p.y,p.z = sample.position
    q.x,q.y,q.z,q.w = sample.quaternion
    v,w = message.twist.twist.linear,message.twist.twist.angular
    v.x,v.y,v.z = sample.linear_velocity
    w.x,w.y,w.z = sample.angular_velocity
    message.pose.covariance,message.twist.covariance = list(sample.pose_covariance),list(sample.twist_covariance)
    return message


def is_current_pair(contract, stamp):
    """A clock-eligible exact pair that the normal contract would select."""
    tick = contract.clock.clock_ns
    return (stamp<=tick and stamp in contract.odometry and stamp in contract.quality
            and not any(stamp<t<=tick and t in contract.quality for t in contract.odometry))


class FeedbackNode(Node):
    def __init__(self,args,trace):
        super().__init__('stage2_feedback_contract')
        self.contract = FeedbackContract(args.feedback_source, truth_comparison=args.truth_comparison,
                                         require_source_status=not args.source_status_optional,
                                         allow_status_covariance=args.allow_status_covariance,
                                         horizontal_marginals=args.horizontal_marginals,
                                         density=args.density,gravity=args.gravity,
                                         require_aligned_datum=os.environ.get('STAGE2_ALIGNED_PRESSURE_DATUM')=='1',
                                         svin2_motion_guard=os.environ.get('STAGE2_SVIN2_MOTION_GUARD','0'),
                                         calibrate_covariance=(args.calibrate_covariance or
                                                               os.environ.get('STAGE2_CALIBRATED_COVARIANCE')=='1'))
        self.trace = trace
        self.selection = args.feedback_source
        self.dispatch_on_pair = args.dispatch_on_pair
        self.last_pair_dispatch = None
        self.applied_odom,self.applied_pressure = None,None
        self.ambiguous = set()
        self.odom = self.create_publisher(Odometry,FEEDBACK_ODOM,16)
        self.status = self.create_publisher(String,FEEDBACK_STATUS,16)
        self.depth = self.create_publisher(FluidPressure,DEPTH_PRESSURE,12)
        self.to_svin2 = self.create_publisher(FluidPressure,SVIN2_PRESSURE,12) if args.publish_svin2_pressure else None
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        self.create_subscription(FluidPressure,args.pressure,self.on_pressure,qos_profile_sensor_data)
        odom_topic = getattr(args,f'{self.selection}_odom')
        self.create_subscription(Odometry,odom_topic,self.on_odom,qos_profile_sensor_data)
        quality_topic = None if self.selection=='truth' else getattr(args,f'{self.selection}_status')
        if quality_topic:
            self.create_subscription(String,quality_topic,self.on_status,16)
        self.sources = {'clock':'/clock','odometry':odom_topic,'pressure':args.pressure}
        if quality_topic:
            self.sources['estimator_status'] = quality_topic
        if self.to_svin2:
            self.create_service(SetBool,SVIN2_PRESSURE+'_enabled',self.on_forward)
        self.steady_clock = TimerClock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.10,self.refresh_source_providers,clock=self.steady_clock)
        self.create_timer(.02,self.publish_snapshot,clock=self.steady_clock)
        self.report('configured',feedback_source=self.selection,odom_input=odom_topic,status_input=quality_topic,
                    pressure_input=args.pressure,truth_comparison=args.truth_comparison,
                    require_source_status=not args.source_status_optional,allow_status_covariance=args.allow_status_covariance,
                    horizontal_marginals=args.horizontal_marginals,
                    covariance_calibrated=self.contract.calibrate_covariance,
                    odom_output=FEEDBACK_ODOM,status_output=FEEDBACK_STATUS,depth_output=DEPTH_PRESSURE,
                    **({'svin2_motion_guard_mode':self.contract.svin2_motion_guard} if self.contract.motion else {}),
                    pressure_forward_output=SVIN2_PRESSURE if self.to_svin2 else None,
                    **({'dispatch_on_pair':True} if self.dispatch_on_pair else {}))

    def report(self,event,**data):
        self.trace.write(json.dumps(dict(event=event,**data),allow_nan=False)+'\n')

    def refresh_source_providers(self):
        # Humble's Python executor doesn't pass publisher info in callbacks.
        # Use actual endpoint IDs, not node names, to catch publisher restarts.
        for stream,topic in self.sources.items():
            gids = {bytes(row.endpoint_gid) for row in self.get_publishers_info_by_topic(topic)}
            if len(gids)>1:
                if stream not in self.ambiguous:
                    self.ambiguous.add(stream)
                    self.contract.observe_provider(stream,b'ambiguous')
                    self.report('multiple_publishers',stream=stream,clock_map_id=self.contract.clock.clock_map_id)
                continue
            self.ambiguous.discard(stream)
            if gids and self.contract.observe_provider(stream,gids.pop()):
                self.report('publisher_epoch_reset',stream=stream,clock_map_id=self.contract.clock.clock_map_id)

    def on_clock(self,message):
        if 'clock' not in self.ambiguous:
            self.contract.observe_clock(stamp_ns(message.clock),monotonic_ns())

    def on_odom(self,message):
        if 'odometry' not in self.ambiguous:
            sample = to_raw(message)
            if self.contract.observe_odom(self.selection,sample,monotonic_ns()):
                self.maybe_dispatch_pair(sample.stamp_ns)

    def on_status(self,message):
        if 'estimator_status' in self.ambiguous:
            return
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if self.contract.observe_status(self.selection,status,monotonic_ns()):
            self.maybe_dispatch_pair(status['source_ns'])

    def maybe_dispatch_pair(self,stamp):
        if (not self.dispatch_on_pair or self.ambiguous & {'clock','odometry','estimator_status'}
                or not is_current_pair(self.contract,stamp)):
            return
        key = self.contract.clock.clock_map_id,stamp
        if key == self.applied_odom or key == self.last_pair_dispatch:
            return
        self.last_pair_dispatch = key
        # Dispatch invalid newest pairs too. The contract decides admission;
        # an explicit rejection must not keep an earlier pose in authority.
        self.publish_snapshot(trigger='source_pair')

    def on_pressure(self,message):
        if 'pressure' in self.ambiguous:
            return
        p = RawPressure(stamp_ns(message.header.stamp),message.header.frame_id,message.fluid_pressure,message.variance)
        self.contract.observe_pressure(p,monotonic_ns())

    def on_forward(self,request,response):
        self.contract.forward_pressure = request.data
        self.report('pressure_forward_changed',enabled=request.data,source_clock_ns=self.contract.clock.clock_ns)
        response.success = True
        response.message = 'only SVIn2 pressure forwarding changed, independent depth unchanged'
        return response

    def publish_snapshot(self,*,trigger='periodic'):
        now = monotonic_ns()
        current = self.contract.evaluate(now)
        state = current.odometry
        key = (current.status['clock_map_id'],state.stamp_ns) if state else None
        publish_odometry = key is not None and key!=self.applied_odom
        status = dict(current.status,svin2_pressure_forwarding=(self.to_svin2 is not None and
                      current.status['svin2_pressure_forwarding']),publish_monotonic_ns=now,
                      output_ns=current.status['source_clock_ns'] or None,
                      output_time_reference='latest_source_clock_at_publish',odometry_published=publish_odometry)
        if self.dispatch_on_pair:
            status['snapshot_dispatch'] = trigger
        # Publish the paired odometry before its status snapshot so a consumer
        # processing the status first cannot observe a transient valid-status /
        # missing-odometry window.
        if publish_odometry:
            self.odom.publish(ros_odom(state))
            self.applied_odom = key
        self.status.publish(String(data=json.dumps(status,allow_nan=False)))
        # Keep pressure delivery on the original periodic path. This probe
        # changes only dispatch of the estimator's status and odometry.
        pressure = self.contract.emitted_pressure(now) if trigger=='periodic' else None
        if pressure:
            key = status['clock_map_id'],pressure.stamp_ns
            if key!=self.applied_pressure:
                m = FluidPressure()
                ros_stamp(m.header,pressure.stamp_ns)
                m.header.frame_id,m.fluid_pressure,m.variance = pressure.frame_id,pressure.pressure_pa,pressure.variance_pa2
                self.depth.publish(m)
                if self.to_svin2 and self.contract.forward_pressure:
                    self.to_svin2.publish(m)
                self.applied_pressure = key
        self.report('snapshot',**status)


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-source',choices=MODES,required=True)
    parser.add_argument('--truth-comparison',action='store_true')
    parser.add_argument('--trace',required=True,type=Path)
    parser.add_argument('--truth-odom',default=SOURCE_ODOM['truth'])
    parser.add_argument('--svin2-odom',default=SOURCE_ODOM['svin2'])
    parser.add_argument('--svin2-status',default=SOURCE_STATUS['svin2'])
    parser.add_argument('--fusion-odom',default=SOURCE_ODOM['fusion'])
    parser.add_argument('--fusion-status',default=SOURCE_STATUS['fusion'])
    parser.add_argument('--pressure',default=SOURCE_PRESSURE)
    parser.add_argument('--density',type=float,default=1031.)
    parser.add_argument('--gravity',type=float,default=9.81)
    parser.add_argument('--source-status-optional',action='store_true',
                        help='only for source ABI where a rigorous release gate qualifies published odometry')
    parser.add_argument('--dispatch-on-pair',action='store_true',
                        help='diagnostic: dispatch newest exact SVIn2 pair without waiting for the status timer')
    parser.add_argument('--allow-status-covariance',action='store_true',
                        help='admit provenanced exact-stamp source-frame covariance if it is not in odometry')
    parser.add_argument('--horizontal-marginals',action='store_true',
                        help='accept native x/y/heading marginals; explicit independent pressure control required')
    parser.add_argument('--calibrate-covariance',action='store_true',
                        help='apply the documented drift-aware SVIn2 pose-covariance calibration')
    parser.add_argument('--publish-svin2-pressure',action='store_true',
                        help='provide a separately interruptible mirror from the same physical pressure source')
    args = parser.parse_args()
    domain = os.environ.get('ROS_DOMAIN_ID','')
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or not domain.isdigit() or not 1<=int(domain)<=232 or int(domain)==73:
        parser.error('this adapter is only for an isolated localhost simulation domain')
    if args.truth_comparison!=(args.feedback_source=='truth'):
        parser.error('truth requires an explicit comparison, and comparison cannot label an estimator run')
    if args.horizontal_marginals and (args.feedback_source!='svin2' or args.source_status_optional):
        parser.error('horizontal marginals require an exact-stamp native SVIn2 status')
    paired_mode = args.feedback_source=='svin2' or (
        args.feedback_source=='fusion' and os.environ.get('STAGE3_B1_FIDUCIAL_AID')=='1'
        and args.fusion_odom=='/stage3/b1_fiducial/odometry'
        and args.fusion_status=='/stage3/b1_fiducial/quality')
    if args.dispatch_on_pair and (not paired_mode or args.source_status_optional):
        parser.error('pair dispatch requires an exact-stamp estimator status')
    if args.feedback_source!='truth' and getattr(args,f'{args.feedback_source}_odom') in (args.truth_odom,SOURCE_ODOM['truth']):
        parser.error('truth topic cannot be selected by an estimator mode')
    if args.pressure in (DEPTH_PRESSURE,SVIN2_PRESSURE):
        parser.error('independent pressure source cannot subscribe to a derived output')
    return args


def main():
    args = parse_args()
    rclpy.init(args=[])
    stop = False

    def halt(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT,halt)
    signal.signal(signal.SIGTERM,halt)
    with args.trace.open('x',buffering=1) as trace:
        node = FeedbackNode(args,trace)
        try:
            while not stop and rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.03)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    main()
