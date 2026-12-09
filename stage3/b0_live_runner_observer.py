"""Read-only ROS graph and sampled live RTAB-Map output for the B0 runner."""

import argparse
import json
from pathlib import Path

import rclpy

from capture_clouds import Capture


LIVE_TF = '/stage3/live_tf'
LIVE_TF_STATIC = '/stage3/live_tf_static'
DERIVED = (
    '/stage3/map/info', '/stage3/map/octomap_grid',
    '/stage3/provisional/odometry',
    '/stage3/stereo/left/camera_info', '/stage3/stereo/right/camera_info',
    LIVE_TF, LIVE_TF_STATIC, '/stage3/sonar/points',
)
AUDITED = (*DERIVED, '/tf', '/tf_static', '/stage3/map/cloud_map', '/bluerov2/odometry',
           '/bluerov2/setpoint/pwm', '/bluerov2/thruster_manager/input_stamped',
           '/stage2/feedback/status', '/stage2/feedback/odometry',
           '/stage3/stereo/left/image_rect', '/stage3/stereo/right/image_rect')


class LiveCapture(Capture):
    def __init__(self):
        self.graph = {t: {'publishers': set(), 'subscribers': set()} for t in AUDITED}
        super().__init__(mapping=True)
        # Looking up /tf through this observer would also apply its private
        # subscription remap. Use an unmapped node for public/private queries.
        self.graph_probe = rclpy.create_node('stage3_live_graph_probe', use_global_arguments=False)

    def audit_endpoints(self):
        for topic, parties in self.graph.items():
            for side, rows in (
                ('publishers', self.graph_probe.get_publishers_info_by_topic(topic)),
                ('subscribers', self.graph_probe.get_subscriptions_info_by_topic(topic)),
            ):
                parties[side].update((x.node_namespace, x.node_name, x.topic_type) for x in rows)
            self.endpoints.update((topic, ns, name) for ns, name, _ in parties['publishers'])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output', type=Path)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = LiveCapture()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save(args.output)
        graph = {topic: {side: [dict(namespace=ns, node=name, type=typ) for ns, name, typ in sorted(rows)]
                         for side, rows in parties.items()} for topic, parties in node.graph.items()}
        (args.output.parent/'graph_endpoints.json').write_text(json.dumps(graph, indent=2)+'\n')
        node.graph_probe.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
