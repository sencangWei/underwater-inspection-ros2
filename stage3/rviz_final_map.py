"""Publish the final recorded B0 fused map and stitched occupancy grid for RViz."""
import argparse
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header

CLOUD_DTYPE = np.dtype({'names': ['x', 'y', 'z', 'rgb', 'source'],
                        'formats': ['<f4', '<f4', '<f4', '<u4', 'u1'],
                        'offsets': [0, 4, 8, 12, 16], 'itemsize': 20})


class FinalMapPublisher(Node):
    def __init__(self, export_dir):
        super().__init__('b0_final_map_publisher')
        self.cloud_pub = self.create_publisher(PointCloud2, '/stage3/opti_acoustic/cloud_map', 1)
        self.map_pub = self.create_publisher(OccupancyGrid, '/stage3/rviz/ogm', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        d = np.load(export_dir / 'final_fused_map.npz')
        xyz = d['xyz'].astype('<f4')
        rgb = d['rgb'].astype('<u4') & 0xffffff
        src = np.clip(d.get('source', np.ones(len(xyz), np.int32)).astype(np.int32),
                      0, 255).astype('u1')
        vals = np.zeros(len(xyz), dtype=CLOUD_DTYPE)
        vals['x'], vals['y'], vals['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        vals['rgb'], vals['source'] = rgb, src
        self.cloud_data = vals.tobytes()
        self.cloud_width = len(vals)
        self.cloud_frame = str(d['frame'])
        self.fields = [PointField(name=name, offset=CLOUD_DTYPE.fields[name][1], count=1,
                                  datatype=PointField.UINT8 if name == 'source' else PointField.FLOAT32)
                       for name in CLOUD_DTYPE.names]
        g = np.load(export_dir / 'stitched_octomap_grid.npz')
        grid = np.asarray(g['grid'], dtype=np.int8)
        self.map = OccupancyGrid()
        self.map.header.frame_id = self.cloud_frame
        self.map.info.resolution = float(g['resolution'])
        self.map.info.width, self.map.info.height = int(grid.shape[1]), int(grid.shape[0])
        self.map.info.origin.position.x, self.map.info.origin.position.y = map(float, g['origin'][:2])
        self.map.info.origin.orientation.w = 1.
        self.map.data = grid.ravel().tolist()
        self.timer = self.create_timer(0.5, self.publish)

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        cloud = PointCloud2(header=Header(stamp=stamp, frame_id=self.cloud_frame), height=1,
                            width=self.cloud_width, fields=self.fields,
                            point_step=CLOUD_DTYPE.itemsize, row_step=len(self.cloud_data),
                            data=self.cloud_data, is_dense=True)
        self.cloud_pub.publish(cloud)
        self.map.header.stamp = stamp
        self.map_pub.publish(self.map)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('export_dir', type=Path)
    args = ap.parse_args()
    rclpy.init()
    node = FinalMapPublisher(args.export_dir)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
