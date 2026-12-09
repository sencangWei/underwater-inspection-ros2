"""Bounded DDS observer for replay evidence; does not publish or read truth."""

import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_msgs.msg import TFMessage

from local_mapping_odom import source_ns


class Capture(Node):
    def __init__(self, mapping):
        super().__init__('stage3_evidence')
        self.rows, self.xyz, self.offset, self.grid = {}, {}, {}, None
        self.grid_ticks, self.tf_edges, self.endpoints = [], set(), set()
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf_static', self.on_tf,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        topics = {'stereo': '/stage3/stereo/points2', 'sonar': '/stage3/sonar/points'}
        if mapping:
            topics['map'] = '/stage3/map/cloud_map'
            self.create_subscription(OccupancyGrid, '/stage3/map/octomap_grid', self.on_grid,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for key, topic in topics.items():
            self.rows[key], self.xyz[key], self.offset[key] = [], [], [0]
            self.create_subscription(PointCloud2, topic, lambda msg, sensor=key: self.cloud(sensor, msg),
                                     qos_profile_sensor_data)
        self.create_timer(1., self.audit_endpoints)

    def on_tf(self, msg):
        self.tf_edges.update((x.header.frame_id, x.child_frame_id) for x in msg.transforms)

    def audit_endpoints(self):
        for topic in ('/tf', '/tf_static', '/stage3/provisional/odometry', '/stage3/map/cloud_map', '/stage3/map/octomap_grid',
                      '/bluerov2/odometry', '/bluerov2/setpoint/pwm'):
            self.endpoints.update((topic, ep.node_namespace, ep.node_name) for ep in self.get_publishers_info_by_topic(topic))

    def on_grid(self, msg):
        data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        tick = source_ns(msg.header.stamp)
        if tick > 0 and (not self.grid_ticks or tick > self.grid_ticks[-1][0]):
            self.grid_ticks.append((tick, time.monotonic_ns()))
        self.grid = (tick, msg.header.frame_id, msg.info.resolution,
                     (msg.info.origin.position.x, msg.info.origin.position.y), data)

    def cloud(self, key, msg):
        tick = source_ns(msg.header.stamp)
        rows = self.rows[key]
        if tick <= 0 or (rows and tick <= rows[-1][0]):
            return
        if len(rows) >= 4096:
            raise RuntimeError('capture frame budget exceeded')
        array = read_points(msg, field_names=('x', 'y', 'z'))
        if len(array) != msg.width * msg.height:
            raise ValueError('malformed cloud dimensions')
        if msg.height > 1:
            stride = 8
            if key == 'stereo':
                # Cycle the sampling offset so long thin features are represented.
                array = array.reshape(msg.height, msg.width)[len(rows) % stride::stride, ::stride].ravel()
        elif key == 'map':
            array = array[::max(1, len(array) // 5000)]
        xyz = np.column_stack([array[name] for name in ('x', 'y', 'z')])
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        rows.append((tick, time.monotonic_ns(), msg.width, msg.height, len(xyz), msg.header.frame_id))
        self.xyz[key].append(xyz)
        self.offset[key].append(self.offset[key][-1] + len(xyz))

    def save(self, path):
        combined = {}
        for key, rows in self.rows.items():
            fields = np.array(rows, dtype=[('tick_ns', 'i8'), ('receive_ns', 'i8'), ('width', 'i8'), ('height', 'i8'),
                                           ('retained_points', 'i8'), ('frame', 'U48')])
            combined[f'{key}_frames'] = fields
            combined[f'{key}_offset'] = np.array(self.offset[key], dtype='i8')
            combined[f'{key}_xyz'] = np.concatenate(self.xyz[key]) if rows else np.empty((0, 3), dtype='f4')
            print(f'{key} frames={len(fields)} nonempty={np.count_nonzero(fields["retained_points"])}', flush=True)
        if self.grid is not None:
            tick, frame, resolution, origin, data = self.grid
            combined.update(grid=data, grid_tick_ns=tick, grid_frame=frame, grid_resolution=resolution, grid_origin_xy=origin)
            combined.update(grid_frames_ns=np.array(self.grid_ticks, dtype=np.int64))
        np.savez_compressed(path, **combined)
        (path.parent/'graph.json').write_text(json.dumps(dict(tf_edges=sorted(self.tf_edges), publishers=sorted(self.endpoints)), indent=2) + '\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output', type=Path)
    ap.add_argument('--mapping', action='store_true')
    args = ap.parse_args()
    rclpy.init()
    node = Capture(args.mapping)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.save(args.output)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
