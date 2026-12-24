"""Write the live clear-water map snapshot for the manual web bridge.

Subscribes to ``/stage3/map/octomap_grid`` (stage3_map occupancy grid) and
``/stage2/feedback/odometry`` (admitted pose) and writes ``<run>/detour.npz``
with the same fields the manual web page already renders: ``state`` (int8
array shaped [nx, ny, 1]; 1 = occupied, 2 = unknown), ``origin``, ``resolution``,
``body`` ([x, y, -depth, yaw]), ``front``, ``stamp``.
"""
import sys
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation


class Bridge(Node):
    def __init__(self, run_dir):
        super().__init__('manual_live_map_bridge')
        self.run_dir = Path(run_dir)
        self.grid = None
        self.pose = None
        self.create_subscription(OccupancyGrid, '/stage3/map/octomap_grid', self.on_grid,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/stage2/feedback/odometry', self.on_odom,
                                 qos_profile_sensor_data)
        self.create_timer(0.5, self.write)

    def on_grid(self, msg):
        w, h = int(msg.info.width), int(msg.info.height)
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        state = np.where(data > 50, 1, np.where(data < 0, 2, 0)).astype(np.int8)
        self.grid = (state.T[:, :, None],  # [nx, ny, 1]
                     np.array([msg.info.origin.position.x, msg.info.origin.position.y,
                               float(msg.info.resolution)]))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        self.pose = [float(p.x), float(p.y), -float(p.z), float(yaw)]

    def write(self):
        if self.grid is None or self.pose is None:
            return
        state, (ox, oy, step) = self.grid
        out = self.run_dir / 'detour.npz'
        tmp = self.run_dir / 'detour.tmp.npz'
        np.savez(tmp, state=state, origin=np.array([ox, oy, -self.pose[2]]),
                 resolution=float(step), body=np.array(self.pose),
                 front=np.zeros(4), stamp=np.int64(self.get_clock().now().nanoseconds))
        tmp.replace(out)


def main():
    run_dir = sys.argv[1]
    rclpy.init()
    node = Bridge(run_dir)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()