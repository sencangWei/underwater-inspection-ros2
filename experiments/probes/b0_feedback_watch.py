"""Read-only B0 probe. Run in its own process, outside the feedback executor."""
import argparse
import json
import os
from pathlib import Path
import signal
from time import monotonic_ns

LIMIT_NS = 250_000_000


class FeedbackWatch:
    """Use local time for missing messages even when /clock stops advancing."""

    def __init__(self, emit):
        self.emit = emit
        self.clock = None
        self.native = None
        self.last_stamp = None
        self.received = None
        self.alarm = False
        self.count = 0
        self.max_gap = 0

    def event(self, kind, now, **fields):
        self.emit(kind, monotonic_ns=now, clock_ns=self.clock, stamp_ns=self.last_stamp,
                  native_ns=self.native, **fields)

    def tick(self, now):
        if self.received is None or self.alarm:
            return
        silence = now - self.received
        age = None if self.clock is None else self.clock - self.last_stamp
        if silence > LIMIT_NS or (age is not None and age > LIMIT_NS):
            self.alarm = True
            self.event('timeout', now, reason='silence' if silence > LIMIT_NS else 'source_age',
                       silence_ns=silence, source_age_ns=age)

    def pose(self, stamp, now):
        # A delayed wakeup may deliver the next pose before we check the timer.
        self.tick(now)
        if stamp <= 0 or (self.last_stamp is not None and stamp <= self.last_stamp):
            return
        if self.received is not None:
            self.max_gap = max(self.max_gap, now - self.received)
        self.last_stamp, self.received = stamp, now
        self.count += 1
        if self.count == 1:
            self.event('armed', now)
        if self.alarm and (self.clock is None or self.clock - stamp <= LIMIT_NS):
            self.alarm = False
            self.event('recovered', now)
        self.tick(now)


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    args = parser.parse_args()
    if os.getenv('ROS_LOCALHOST_ONLY') != '1':
        parser.error('use the isolated simulation domain with ROS_LOCALHOST_ONLY=1')

    def stamp(header_stamp):
        return header_stamp.sec * 1_000_000_000 + header_stamp.nanosec

    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    with args.trace.open('x', buffering=1) as trace:
        def emit(event, **row):
            trace.write(json.dumps(dict(event=event, **row)) + '\n')

        watch = FeedbackWatch(emit)
        rclpy.init(args=[])
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        node = rclpy.create_node('b0_feedback_watch', enable_rosout=False,
                                 start_parameter_services=False)

        def on_clock(msg):
            watch.clock = stamp(msg.clock)

        def on_native(msg):
            watch.native = stamp(msg.header.stamp)

        def on_pose(msg):
            watch.pose(stamp(msg.header.stamp), monotonic_ns())

        node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/stage2_vio/okvis_odometry', on_native, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/stage2/feedback/odometry', on_pose, qos_profile_sensor_data)
        emit('ready', pid=os.getpid(), affinity=sorted(os.sched_getaffinity(0)), limit_ns=LIMIT_NS)
        last, max_poll = monotonic_ns(), 0
        try:
            while not stopping and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.005)
                now = monotonic_ns()
                max_poll = max(max_poll, now - last)
                last = now
                watch.tick(now)
        finally:
            watch.event('stopped', monotonic_ns(), count=watch.count, alarm=watch.alarm,
                        max_poll_ns=max_poll, max_gap_ns=watch.max_gap)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
