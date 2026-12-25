"""Republish the canonical live stage3 TF topics onto /tf and /tf_static for RViz.

The live clear-water stack publishes its map->odom->base TF on
/stage3/live_tf and /stage3/live_tf_static (private to stage3 nodes).  RViz's
default TF listener reads /tf and /tf_static, so this relay copies the
canonical stage3 transforms onto the standard topics without touching the
robot TF also published on /tf by Stonefish.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class LiveTfRelay(Node):
    def __init__(self):
        super().__init__('b0_live_tf_relay')
        self.pub = self.create_publisher(TFMessage, '/tf', 50)
        static_qos = QoSProfile(depth=1,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.pub_static = self.create_publisher(TFMessage, '/tf_static', static_qos)
        self.create_subscription(TFMessage, '/stage3/live_tf', self.pub.publish, 50)
        self.create_subscription(TFMessage, '/stage3/live_tf_static',
                                 self.on_static, static_qos)

    def on_static(self, msg):
        self.pub_static.publish(msg)


def main():
    rclpy.init()
    node = LiveTfRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
