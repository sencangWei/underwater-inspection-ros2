"""Publish only the newest complete stereo pair, gated on estimator idleness.

The estimator cannot process 10 Hz of 400-feature stereo in real time on this
CPU.  Feeding it every frame makes its internal queue grow, so feedback ages
past the 250 ms contract.  This node keeps one pending pair, discards stale
pairs, and releases the newest one as soon as the estimator has finished the
previous frame (one odometry message per optimized frame).  A timeout keeps
frames flowing for bootstrap and recovery.  IMU is untouched: the estimator
receives every IMU sample on its own topic.
"""
from struct import unpack_from
from time import monotonic

FALLBACK_S = 0.25  # release even without new odometry (bootstrap / recovery)


def stamp(data):
    # ROS 2 little-endian CDR; header.stamp is first in Image and Odometry.
    if data[:2] != b'\x00\x01':
        raise ValueError('unexpected CDR representation')
    sec, ns = unpack_from('<iI', data, 4)
    return sec * 1_000_000_000 + ns


class LatestPair:
    def __init__(self, publish, fallback=FALLBACK_S):
        self.publish = publish
        self.fallback = fallback
        self.pending = {}
        self.ready = None
        self.sent = -1
        self.idle = True          # bootstrap: nothing is being processed yet
        self.last = None

    def image(self, eye, data):
        t = stamp(data)
        if t <= self.sent:
            return
        pair = self.pending.setdefault(t, [None, None])
        pair[eye] = data
        if all(pair):
            del self.pending[t]
            self.ready = (t, pair)
            self.pending.clear()  # only the newest frame matters
        while len(self.pending) > 2:
            del self.pending[min(self.pending)]
        self.dispatch()

    def odom(self):
        # One odometry per optimized stereo state: the estimator just finished.
        self.idle = True
        self.dispatch()

    def dispatch(self):
        if not self.ready:
            return
        now = monotonic()
        if not (self.idle or self.last is None or now - self.last >= self.fallback):
            return
        self.sent, pair = self.ready
        self.ready = None
        self.idle = False
        self.last = now
        self.publish(pair)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node('manual_latest_stereo')
    sides = ('left', 'right')
    pubs = [node.create_publisher(Image, '/manual/stereo/' + side, 1) for side in sides]

    def publish(pair):
        for pub, data in zip(pubs, pair):
            pub.publish(data)

    gate = LatestPair(publish)
    for i, side in enumerate(sides):
        node.create_subscription(
            Image, '/bluerov2/stereo/' + side + '/image_color',
            lambda data, eye=i: gate.image(eye, data),
            qos_profile_sensor_data, raw=True)
    node.create_subscription(Odometry, '/stage2_vio/okvis_odometry',
                             lambda _msg: gate.odom(),
                             qos_profile_sensor_data, raw=True)
    node.create_timer(0.01, gate.dispatch)
    rclpy.spin(node)


if __name__ == '__main__':
    main()