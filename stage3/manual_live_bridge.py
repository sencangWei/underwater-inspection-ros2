"""Write the live map snapshot for the manual web page.

Occupancy is the accumulated 3-D ProbabilityMap (stereo + Echo sonar) that
``live_probability_map.py`` dumps as ``grid_state`` / ``grid_origin`` /
``grid_step`` in stage3_map (-1 unknown, 0 free, 1 occupied).  The body pose
comes from ``/stage3/live_tf`` (stage3_map -> stage3_odom -> base) and the
planner live map, planned path and web goal are taken from
``/stage3/nav/live_map``, ``/stage3/nav/plan_path`` and ``/manual/goal``.
Everything is written in stage3_map to ``<run>/detour.npz`` for
``manual_web.py``: ``state`` [nx, ny, nz], ``origin``, ``resolution``,
``body`` [x, y, z, yaw], ``front``, ``stamp`` plus optional ``plan`` [N, 3],
``goal`` [2], ``nav`` [h, w] (1 = blocked), ``nav_origin``, ``nav_res``.
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from sensor_msgs.msg import CameraInfo, Image

from manual_hold import anchor, corroborated, displacement, gray
from stereo_rig import read_stereo_rig
import rclpy
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from tf2_msgs.msg import TFMessage

BUS = Path('/manual')


class Bridge(Node):
    def __init__(self, run_dir):
        super().__init__('manual_live_map_bridge')
        self.run_dir = Path(run_dir)
        cv2.setNumThreads(1)
        mounts, self.baseline = read_stereo_rig(self.run_dir/'config_snapshot/robot.scn')
        self.mount = mounts['left']
        self.intrinsics = self.keyframe = self.release = None
        self.last_check = 0
        self.pairs = {}
        self.create_subscription(CameraInfo, '/stage3/stereo/left/camera_info',
                                 self.on_camera, qos_profile_sensor_data)
        for side in ('left', 'right'):
            self.create_subscription(Image, f'/stage3/stereo/{side}/image_rect',
                                     lambda msg, s=side: self.on_hold_image(msg, s),
                                     qos_profile_sensor_data)
        self.tf_mo = None
        self.tf_ob = None
        self.pose = None
        self.front = [0.0, 0.0, 0.0, 0.0]
        self.grid = None
        self.grid_mtime = None
        self.plan = None
        self.goal = None
        self.nav = None
        self.create_subscription(TFMessage, '/stage3/live_tf', self.on_tf, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/stage3/nav/live_map', self.on_nav_map, map_qos)
        self.create_subscription(NavPath, '/stage3/nav/plan_path', self.on_plan, 10)
        self.create_timer(0.25, self.read_bus)
        self.create_timer(0.5, self.write)

    def on_camera(self, info):
        self.intrinsics = np.array(info.p).reshape(3, 4)[:, :3].copy()

    def on_hold_image(self, msg, side):
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if self.intrinsics is None or stamp - self.last_check < 80_000_000:
            return
        pair = self.pairs.setdefault(stamp, {})
        pair[side] = msg
        if len(self.pairs) > 4:
            del self.pairs[min(self.pairs)]
        if len(pair) != 2:
            return
        self.last_check = stamp
        self.pairs.clear()
        try:
            release = json.loads((BUS/'state').read_text()).get('hold_since_ns')
            if release is None or stamp < release:
                return
            if self.release != release:
                self.release, self.keyframe = release, None
                self.previous_delta = None
            if self.keyframe is None and stamp-release > 700_000_000:
                return
            trace = []
            left = gray(pair['left'])
            if self.keyframe is None:
                self.keyframe = anchor(left, gray(pair['right']), self.intrinsics, self.baseline)
            delta = (displacement(self.keyframe, left, self.intrinsics, self.mount, trace)
                     if self.keyframe is not None else None)
            status = 'rejected' if trace else 'no_anchor'
            if delta is not None:
                verified = corroborated(self.previous_delta, stamp, delta)
                self.previous_delta = (stamp, delta)
                status = 'unconfirmed'
                if verified:
                    tmp = BUS/'hold_delta.tmp'
                    tmp.write_text(json.dumps([release, stamp, *delta]))
                    tmp.replace(BUS/'hold_delta')
                    status = 'published'
            with (self.run_dir/'hold_observations.jsonl').open('a') as f:
                f.write(json.dumps(dict(release_ns=release, stamp_ns=stamp,
                                        status=status, attempts=trace)) + '\n')
        except (OSError, ValueError, KeyError, cv2.error, np.linalg.LinAlgError):
            return  # Invalid observations expire at the controller.

    def on_tf(self, msg):
        for tf in msg.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            if key not in (('stage3_map', 'stage3_odom'), ('stage3_odom', 'stage3_base_link')):
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            tr = np.array([t.x, t.y, t.z], dtype=float)
            rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
            if key == ('stage3_map', 'stage3_odom'):
                self.tf_mo = (rot, tr)
            else:
                self.tf_ob = (rot, tr)
        if self.tf_mo is None or self.tf_ob is None:
            return
        (r_mo, t_mo), (r_ob, t_ob) = self.tf_mo, self.tf_ob
        p = r_mo.apply(t_ob) + t_mo
        fwd = (r_mo * r_ob).apply(np.array([1.0, 0.0, 0.0]))
        yaw = math.atan2(float(fwd[1]), float(fwd[0]))
        self.pose = [float(p[0]), float(p[1]), float(p[2]), yaw]
        self.front = [math.cos(yaw), math.sin(yaw), 0.0, 0.0]

    def on_nav_map(self, msg):
        if msg.header.frame_id != 'stage3_map' or not msg.info.width * msg.info.height:
            return
        data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.nav = (np.asarray(data >= 50, dtype=np.uint8),
                    np.array([msg.info.origin.position.x, msg.info.origin.position.y]),
                    float(msg.info.resolution))

    def on_plan(self, msg):
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                        for p in msg.poses], dtype=np.float32)
        self.plan = pts if len(pts) >= 2 else None

    def read_bus(self):
        try:
            goal = np.asarray(json.loads((BUS / 'goal').read_text()), dtype=float)
            self.goal = goal if goal.shape == (2,) else None
        except (OSError, ValueError, TypeError):
            self.goal = None

    def refresh_grid(self):
        path = self.run_dir / 'probability_map_full.npz'
        try:
            mtime = path.stat().st_mtime_ns
        except OSError:
            return
        if mtime == self.grid_mtime:
            return
        try:
            with np.load(path) as f:
                if 'grid_state' not in f.files:
                    return
                state = np.asarray(f['grid_state'], dtype=np.int8).copy()
                origin = np.asarray(f['grid_origin'], dtype=float).copy()
                step = float(f['grid_step'])
        except (OSError, ValueError, KeyError):
            return
        self.grid = (state, origin, step)
        self.grid_mtime = mtime

    def write(self):
        self.refresh_grid()
        if self.grid is None or self.pose is None:
            return
        state, origin, step = self.grid
        fields = dict(state=state, origin=origin, resolution=float(step),
                      body=np.array(self.pose, dtype=float),
                      front=np.array(self.front, dtype=float),
                      stamp=np.int64(self.get_clock().now().nanoseconds))
        if self.plan is not None:
            fields['plan'] = self.plan
        if self.goal is not None:
            fields['goal'] = self.goal
        if self.nav is not None:
            nav, nav_origin, nav_res = self.nav
            fields['nav'] = nav
            fields['nav_origin'] = nav_origin
            fields['nav_res'] = np.float64(nav_res)
        out = self.run_dir / 'detour.npz'
        tmp = self.run_dir / 'detour.tmp.npz'
        np.savez(tmp, **fields)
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
