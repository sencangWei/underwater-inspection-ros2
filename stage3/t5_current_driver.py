"""Apply the frozen T5 current on the same source clock as the navigation pilot."""

import argparse
from collections import OrderedDict
import json
from pathlib import Path
import sys

import yaml


ROOT = Path(__file__).resolve().parents[1]
STAGE1_TOOLS = ROOT / 'stage1' / 'tools'
SOURCE_CONFIG = ROOT / 'stage1' / 'config' / 'T5.yaml'
REQUEST_TOPIC = '/stage1/current/velocity'
APPLIED_TOPIC = '/stage1_sim/current_velocity_applied'
PILOT_EVENT_TOPIC = '/stage2/pilot/event'
NS = 1_000_000_000
ACK_TIMEOUT_NS = NS  # Same applied-bridge deadline as the T5 hold pilot.

if str(STAGE1_TOOLS) not in sys.path:
    sys.path.insert(0, str(STAGE1_TOOLS))
from current_profile import update_period, velocity_at


def profile_for(condition, source=SOURCE_CONFIG):
    """Reject any navigation snapshot that changes the shared optical/flow case."""
    snapshot = yaml.safe_load(condition.read_text())
    canonical = yaml.safe_load(source.read_text())
    if (snapshot.get('case') != 'T5' or snapshot.get('jerlov') != canonical['jerlov']
            or snapshot.get('current') != canonical['current']
            or canonical['current'].get('profile') != 'varying_horizontal'
            or canonical['current'].get('variation') != 'both'):
        raise ValueError('navigation must use the canonical joint speed/bearing T5 case')
    return snapshot['current']


class CurrentSchedule:
    def __init__(self, profile):
        self.profile = profile
        self.period_ns = round(update_period(profile) * NS)
        self.start_ns = None
        self.index = -1
        self.pending = OrderedDict()
        self.last_ack_ns = None

    def start(self, stamp):
        if type(stamp) is int and stamp > 0 and self.start_ns is None:
            self.start_ns = stamp

    def request(self, stamp, connected):
        if self.start_ns is None or stamp < self.start_ns:
            return None
        if stamp - (self.last_ack_ns or self.start_ns) > ACK_TIMEOUT_NS:
            raise RuntimeError('T5 applied-current bridge acknowledgement timed out')
        index = (stamp - self.start_ns) // self.period_ns
        if index <= self.index or not connected:
            return None
        self.index = index
        vector = velocity_at(self.profile, index * self.period_ns / NS)
        self.pending[vector] = index, stamp
        if len(self.pending) > 16:
            self.pending.popitem(last=False)
        return index, vector

    def acknowledge(self, stamp, vector):
        sent = self.pending.pop(vector, None)
        if sent is not None:
            self.last_ack_ns = stamp
        return sent


def main():
    from geometry_msgs.msg import Vector3
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('condition', type=Path)
    cli.add_argument('trace', type=Path)
    args = cli.parse_args()
    schedule = CurrentSchedule(profile_for(args.condition))
    rclpy.init()
    node = rclpy.create_node('stage3_t5_current_driver')
    publisher = node.create_publisher(Vector3, REQUEST_TOPIC, 10)
    now = 0

    try:
        with args.trace.open('x', buffering=1) as trace:
            def report(event, **fields):
                trace.write(json.dumps(dict(event=event, source_ns=now, **fields), allow_nan=False)+'\n')

            def send():
                request = schedule.request(now, publisher.get_subscription_count() > 0)
                if request is not None:
                    index, vector = request
                    publisher.publish(Vector3(x=vector[0], y=vector[1], z=vector[2]))
                    report('variable_current_requested', step=index, velocity_ned_mps=vector)

            def clock(message):
                nonlocal now
                stamp = message.clock.sec * NS + message.clock.nanosec
                if stamp < now:
                    raise RuntimeError('T5 cannot continue on a regressed source clock')
                if stamp > now:
                    now = stamp
                    send()

            def event(message):
                row = json.loads(message.data)
                if (schedule.start_ns is None and row.get('event') == 'task_started'
                        and row.get('feedback_source') == 'svin2'):
                    schedule.start(row.get('source_ns'))
                    if schedule.start_ns is not None:
                        report('current_profile_started', task_source_ns=schedule.start_ns)
                        send()

            def applied(message):
                vector = message.x, message.y, message.z
                result = schedule.acknowledge(now, vector)
                if result is not None:
                    index, request_stamp = result
                    report('variable_current_applied', step=index, velocity_ned_mps=vector,
                           request_source_ns=request_stamp,
                           source_time_basis='latest source clock at bridge callback')

            node.create_subscription(Clock, '/clock', clock, qos_profile_sensor_data)
            node.create_subscription(String, PILOT_EVENT_TOPIC, event, 16)
            node.create_subscription(Vector3, APPLIED_TOPIC, applied, 10)
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
