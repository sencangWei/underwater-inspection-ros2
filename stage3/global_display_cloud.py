"""Opt-in stereo display for one B0 run. Never supplies navigation or pose data."""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

FRAME = 'stage3_odom'
POINT = np.dtype([('xyz', '<f4', 3), ('rgb', '<u4')])
VOXEL = .03
SUPPORT = .15


class DisplayCloud:
    """Keep one original sample per voxel. Two different source frames must agree."""

    def __init__(self, capacity=500_000):
        self.slots = {}
        self.samples = np.empty(capacity, dtype=POINT)
        self.repeated = np.zeros(capacity, bool)
        self.stamp = -1
        self.full = False

    def add(self, stamp, points):
        if stamp <= self.stamp:
            return
        self.stamp = stamp
        xyz = points['xyz']
        # The B0 volume is much smaller than the signed 16-bit cell range.
        cells = np.floor(xyz.astype(np.float64) / VOXEL)
        valid = (np.abs(cells) < 32768).all(axis=1)
        keys = cells[valid].astype(np.int64) @ [1 << 32, 1 << 16, 1]
        keys, first = np.unique(keys, return_index=True)
        first = np.flatnonzero(valid)[first]
        new = []
        offset = len(self.slots)
        for i, key in enumerate(keys.tolist()):
            slot = self.slots.get(key)
            if slot is not None:
                self.repeated[slot] = True
            elif len(self.slots) < len(self.samples):
                self.slots[key] = len(self.slots)
                new.append(i)
            else:
                self.full = True
        self.samples[offset:len(self.slots)] = points[first[new]]

    def supported(self, centers):
        n = len(self.slots)
        points = self.samples[:n][self.repeated[:n]]
        dist, _ = cKDTree(centers).query(points['xyz'], distance_upper_bound=SUPPORT)
        return points[np.isfinite(dist)]


def write_ply(path, points):
    """Binary PLY with unmodified camera colour and measured XYZ."""
    vertices = np.empty(len(points), dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)])
    vertices['xyz'] = points['xyz']
    for i, shift in enumerate((16, 8, 0)):
        vertices['rgb'][:, i] = (points['rgb'] >> shift) & 255
    with path.open('wb') as stream:
        stream.write(('ply\nformat binary_little_endian 1.0\ncomment frame stage3_odom\n'
                      f'element vertex {len(points)}\nproperty float x\nproperty float y\n'
                      'property float z\nproperty uchar red\nproperty uchar green\n'
                      'property uchar blue\nend_header\n').encode('ascii'))
        vertices.tofile(stream)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='current run with probability_map_full.npz')
    args, ros_args = parser.parse_known_args()
    snapshot = args.run / 'probability_map_full.npz'
    rclpy.init(args=ros_args)
    node = rclpy.create_node('b0_global_display')
    output = node.create_publisher(PointCloud2, '/b0/cloud_global', 1)
    cloud = DisplayCloud()
    template = None
    last = None

    def receive(msg):
        nonlocal template
        if (msg.header.frame_id != FRAME or msg.is_bigendian or msg.point_step != 16
                or [(f.name, f.offset, f.datatype) for f in msg.fields] !=
                [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('rgb', 12, 7)]):
            return
        stamp = msg.header.stamp
        cloud.add(stamp.sec*10**9 + stamp.nanosec, np.frombuffer(msg.data, POINT))
        template = msg

    def update():
        nonlocal last
        if template is None or not snapshot.exists():
            return
        revision = (snapshot.stat().st_mtime_ns, cloud.stamp)
        if revision == last:
            return
        with np.load(snapshot) as data:
            points = cloud.supported(data['centers'])
        tmp = args.run / 'display_cloud.tmp'
        write_ply(tmp, points)
        tmp.replace(args.run / 'display_cloud.ply')
        msg = PointCloud2(header=template.header, fields=template.fields, height=1,
                          width=len(points), point_step=16, row_step=16*len(points),
                          data=points.tobytes(), is_dense=True)
        output.publish(msg)
        last = revision
        node.get_logger().info(f'visible={len(points)} cells={len(cloud.slots)} full={cloud.full}')

    node.create_subscription(PointCloud2, '/b0/stereo_samples', receive, qos_profile_sensor_data)
    node.create_timer(2., update)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
