"""Live ProbabilityMap occupancy layer (the 2026-12-16 demo rules) for the live
acceptance chain.

RTAB-Map / SVIn2 still provide the pose and loop-closure correction.  This node
replaces RTAB's OctoMap as the occupancy source:

  * stereo: rectified left/right images -> SGBM depth -> stride-6 cloud ->
    ProbabilityMap.stereo() (hit +2 / miss -1 ray carving, independent views,
    dense patch, isolation checks), 10 cm voxels;
  * Echo FLS: decoded returns + conservative free rays -> ProbabilityMap.observe();
  * every ~0.3 s a local crop around the robot (local_passage.local_grid)
    publishes
      /b0/occupied          CUBE_LIST of state==1 voxels (stage3_odom, height-coloured)
      /b0/cloud             sparse 4 cm stereo RGB + orange Echo cloud (stage3_odom)
      /b0/probability_grid  OccupancyGrid in stage3_map (robot-depth slab) for the
                            nav2 replanner live obstacle overlay.

The map itself lives in stage3_odom; when publishing to stage3_map the current
stage3_map->stage3_odom TF (RTAB/echo map correction) is applied, so loop closure
moves the local window with the corrected pose.
"""
import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header
from geometry_msgs.msg import Point
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation, Slerp

_ROOT = Path(__file__).resolve().parents[1]
for _path in (_ROOT / 'src', _ROOT):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import sonar_hardware
from b0.mapping.sonar_cloud import decode_fls, fan_directions, pose_values
from b0.mapping.fls_free import projected_free_ends
from probability_map import ProbabilityMap
from local_passage import local_grid
from local_mapping_odom import FLIP
from reconstruct_stereo_surface import cloud_xyz, read_stereo_rig, rgb_decode, stereo_depth, stereo_matcher

ODOM = 'stage3_odom'
MAP = 'stage3_map'
STEREO = '/stage3/stereo'
FLS_TOPIC = '/bluerov2/optical_acoustic_fls/image'
ODOM_TOPIC = '/stage3/provisional/odometry'
LIVE_TF = '/stage3/live_tf'
MIN_PEAK = 18
SLAB_HALF = 0.40          # planner obstacle slab thickness around the robot depth
CLOUD_WINDOW_NS = 60_000_000_000
CLOUD_VOXEL = 0.04
CLOUD_STRIDE = 400
FLS_FREE_MAX_RANGE = 6.0


class ProbabilityMapNode(Node):
    def __init__(self, scene: Path, *, period=0.30):
        super().__init__('b0_live_probability_map')
        cv2.setNumThreads(1)
        self.layout = sonar_hardware.read_layout(str(scene))
        # Forward Echo FLS + both tilted Omniscan3D fans: every fls-type sensor
        # is an independent sonar source for ProbabilityMap.
        self.sonar = []
        for spec, color in [(self.layout.fls, 0xFFAD35)] + [
                (spec, 0x5FE0B4) for spec in self.layout.omniscan]:
            p_mount, r_mount = sonar_hardware.mount(spec)
            self.sonar.append(dict(
                spec=spec, frame=spec.frame, color=color,
                dirs=fan_directions(spec.beams, spec.horizontal_fov),
                p=p_mount, r=r_mount))
        self.sonar_by_frame = {s['frame']: s for s in self.sonar}
        mounts, self.baseline = read_stereo_rig(scene)
        self.mount = mounts['left']
        self.volume = ProbabilityMap(check_isolation=True)
        self.origin = np.asarray(self.volume.origin, dtype=float)
        self.hi = self.origin + np.asarray(self.volume.shape, dtype=float) * 0.1 - 0.02
        self.lo = self.origin + 0.02
        self.epoch = 'live'

        self.poses = {}
        self.packets = {}
        self.pending = {}
        self.latest_stamp = 0
        self.map_tf = None            # (R, t) stage3_odom -> stage3_map
        self.last_body = None         # (stamp, p, q) latest odometry pose
        self.counts = dict(stereo=0, stereo_frames=0, stereo_dropped=0, stereo_error=0,
                           sonar=0, sonar_frames=0, sonar_dropped=0, sonar_error=0,
                           snapshots=0, occupied=0, cube_points=0)
        for s in self.sonar:
            self.counts['sonar_' + s['spec'].name] = 0

        # Generous queues: the 0.3 s snapshot blocks the single-threaded
        # executor briefly, and the 100 Hz odometry must not be dropped
        # (a missing pose bracket drops that scan from ProbabilityMap).
        def qos(depth):
            return QoSProfile(depth=depth, history=HistoryPolicy.KEEP_LAST,
                              reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        for side in ('left', 'right'):
            self.create_subscription(Image, f'{STEREO}/{side}/image_rect',
                                     lambda m, s=side: self.on_stereo(s, 'image', m), qos(30))
            self.create_subscription(CameraInfo, f'{STEREO}/{side}/camera_info',
                                     lambda m, s=side: self.on_stereo(s, 'info', m), qos(30))
        for index, s in enumerate(self.sonar):
            self.create_subscription(Image, s['spec'].topic,
                                     lambda m, i=index: self.on_sonar(i, m), qos(30))
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, qos(1000))
        self.create_subscription(TFMessage, LIVE_TF, self.on_tf, qos(20))

        self.occ_pub = self.create_publisher(Marker, '/b0/occupied', 1)
        self.cloud_pub = self.create_publisher(PointCloud2, '/b0/cloud', 1)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/b0/probability_grid', 1)

        self.cloud_buf = deque()
        self.last_cloud = 0.0
        self.last_snap = 0.0
        self.period = float(period)
        self.play_matcher = None
        self.play_k = None
        self.create_timer(0.05, self.flush_pending)
        self.create_timer(0.05, self.tick)

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != (ODOM, 'stage3_base_link'):
            return
        try:
            p, q = pose_values(msg.pose.pose.position, msg.pose.pose.orientation)
        except ValueError:
            return
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        self.poses[stamp] = (p, q)
        self.last_body = (stamp, p, q)
        while len(self.poses) > 400:
            self.poses.pop(min(self.poses))

    def on_tf(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == (MAP, ODOM):
                try:
                    t, r = pose_values(tf.transform.translation, tf.transform.rotation)
                except ValueError:
                    continue
                self.map_tf = (r.as_matrix(), t)

    def _pose_at(self, stamp):
        if not self.poses:
            return None
        keys = sorted(self.poses)
        import bisect
        i = bisect.bisect_left(keys, stamp)
        if i < len(keys) and keys[i] == stamp:
            return self.poses[stamp]
        if i == 0 or i >= len(keys) or keys[i] - keys[i - 1] > 150_000_000:
            return None
        lo, hi = keys[i - 1], keys[i]
        (p0, r0), (p1, r1) = self.poses[lo], self.poses[hi]
        f = (stamp - lo) / float(hi - lo)
        rot = Slerp([0., 1.], Rotation.from_quat([r0.as_quat(), r1.as_quat()]))(f)
        return p0 + (p1 - p0) * f, rot

    def on_stereo(self, side, kind, msg):
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp <= 0:
            return
        packet = self.packets.setdefault(stamp, {})
        packet[(side, kind)] = msg
        if len(packet) < 4:
            if len(self.packets) > 16:
                self.packets.pop(min(self.packets))
            return
        self.packets.pop(stamp, None)
        try:
            info = packet[('left', 'info')]
            k = (float(info.p[0]), float(info.p[5]), float(info.p[2]), float(info.p[6]))
            for key in (('left', 'image'), ('right', 'image')):
                img = packet[key]
                if img.encoding != 'rgb8' or (img.width, img.height) != (info.width, info.height):
                    raise ValueError('unexpected stereo image')
            self._queue(stamp, 100, (packet, k))
        except (ValueError, KeyError):
            self.counts['stereo_dropped'] += 1

    def on_sonar(self, index, msg):
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp <= 0:
            return
        self._queue(stamp, index, msg)

    def _queue(self, stamp, channel, payload):
        self.pending[(stamp, channel)] = payload
        self.counts['stereo' if channel == 100 else 'sonar'] += 1
        if stamp > self.latest_stamp:
            self.latest_stamp = stamp
        while len(self.pending) > 4000:
            self.pending.pop(min(self.pending))

    # ------------------------------------------------------------ processing
    def flush_pending(self):
        if not self.pending:
            return
        cutoff = self.latest_stamp - 350_000_000
        stale = self.latest_stamp - 3_000_000_000
        for key in sorted(self.pending):
            if key[0] > cutoff:
                break
            # A scan waits for its odometry bracket (the single-threaded
            # executor may process queued images before the matching pose).
            if self._pose_at(key[0]) is None:
                if key[0] < stale:
                    self.pending.pop(key)
                    self.counts['stereo_dropped' if key[1] == 100 else 'sonar_dropped'] += 1
                continue
            payload = self.pending.pop(key)
            if key[1] == 100:
                self._apply_stereo(key[0], payload)
            else:
                self._apply_sonar(key[1], key[0], payload)

    def _valid_stamp(self, stamp, sonar):
        """ProbabilityMap.observe needs strictly increasing (stamp, sonar-first)
        order; two sonar sensors sharing a source stamp are nudged by 1 ns."""
        order = (stamp, 0 if sonar else 1)
        if order <= self.volume.last:
            stamp = self.volume.last[0] + 1
        return stamp

    def _clip_to_volume(self, center, ends):
        """Keep free-ray ends inside the fixed ProbabilityMap volume."""
        dirs = ends - center
        t = np.ones(len(ends))
        for axis in range(3):
            d = dirs[:, axis]
            with np.errstate(divide='ignore', invalid='ignore'):
                hi = np.where(d > 1e-9, (self.hi[axis] - center[axis]) / d, np.inf)
                lo = np.where(d < -1e-9, (self.lo[axis] - center[axis]) / d, np.inf)
            t = np.minimum(t, np.minimum(hi, lo))
        keep = t > 1e-3
        return center + dirs[keep] * t[keep, None]

    def _inside(self, xyz):
        return np.all((xyz >= self.lo) & (xyz <= self.hi), axis=1)

    def _apply_stereo(self, stamp, payload):
        packet, k = payload
        pose = self._pose_at(stamp)
        if pose is None:
            self.counts['stereo_dropped'] += 1
            return
        p, q = pose
        try:
            left = rgb_decode(packet[('left', 'image')])
            right = rgb_decode(packet[('right', 'image')])
            fx, fy, cx, cy = k
            fb = fx * self.baseline
            if self.play_k != k:
                self.play_matcher = stereo_matcher(fb)
                self.play_k = k
            depth, _, _ = stereo_depth(left, right, fb, self.play_matcher)
            v, u = np.nonzero(depth[::6, ::6] > 0)
            v, u = v * 6, u * 6
            xyz_sensor = cloud_xyz(depth[v, u], u, v, k)
            center = p + q.apply(FLIP.apply(self.mount.position))
            rotation = q * FLIP * self.mount.rotation
            xyz = rotation.apply(xyz_sensor) + center
            inside = self._inside(xyz)
            xyz = xyz[inside]
            colors = left[v[inside], u[inside]]
            gray = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
            if len(xyz):
                stamp_eff = self._valid_stamp(stamp, False)
                self.volume.stereo(stamp_eff, self.epoch, center, xyz, rotation.as_quat(),
                                   fb, intrinsics=np.asarray(k), gray=gray)
                self.counts['stereo_frames'] += 1
                stride = max(1, len(xyz) // CLOUD_STRIDE)
                disp = xyz[::stride]
                rgb = colors[::stride].astype(np.uint32)
                words = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
                self.cloud_buf.append((stamp, disp, words))
        except Exception:
            self.counts['stereo_error'] += 1

    def _apply_sonar(self, index, stamp, msg):
        info = self.sonar[index]
        spec = info['spec']
        pose = self._pose_at(stamp)
        if pose is None:
            self.counts['sonar_dropped'] += 1
            return
        p, q = pose
        try:
            points = decode_fls(msg, spec, info['dirs'], min_peak=MIN_PEAK)
            body = info['p'] + info['r'].apply(points) if len(points) else points
            center = p + q.apply(info['p'])
            hits = p + q.apply(body) if len(body) else body
            if len(hits):
                hits = hits[self._inside(hits)]
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
            ends = projected_free_ends(
                image, center, q, info['r'], info['dirs'],
                shape=(spec.bins, spec.beams), min_range=spec.range_min,
                max_range=min(spec.range_max, FLS_FREE_MAX_RANGE),
                neighbor_bins=spec.neighbor_bins)
            if len(ends):
                ends = self._clip_to_volume(center, ends)
            stamp_eff = self._valid_stamp(stamp, True)
            self.volume.observe(stamp_eff, self.epoch, center, hits, ends, sonar=True)
            self.volume.record_center(stamp_eff, self.epoch, p)
            self.counts['sonar_frames'] += 1
            self.counts['sonar_' + spec.name] += 1
            if len(hits):
                stride = max(1, len(hits) // CLOUD_STRIDE)
                disp = hits[::stride]
                self.cloud_buf.append((stamp, disp.astype('<f4'),
                                       np.full(len(disp), info['color'], dtype=np.uint32)))
        except Exception:
            self.counts['sonar_error'] += 1

    # -------------------------------------------------------------- outputs
    def tick(self):
        now = time.monotonic()
        if self.last_body is not None and now - self.last_snap >= self.period:
            self.last_snap = now
            self.snapshot()
        if now - self.last_cloud >= 0.35:
            self.last_cloud = now
            self.publish_cloud()

    def snapshot(self):
        _, p, q = self.last_body
        try:
            grid = local_grid(self.volume, p, p + q.apply(np.array([1., 0., 0.])))
        except Exception:
            return
        state = grid['state']
        origin = np.asarray(grid['origin'], dtype=float)
        res = float(grid['resolution'])
        occ = np.argwhere(state == 1)
        centers = origin + (occ + 0.5) * res
        self.counts['snapshots'] += 1
        self.counts['occupied'] = int(len(centers))
        self.counts['cube_points'] = int(len(centers))
        self._publish_occupied(centers, res)
        self._publish_nav_grid(centers, p[2])

    def _publish_occupied(self, centers, res):
        marker = Marker()
        marker.header.frame_id = ODOM
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'probability_map'
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = res * 0.94
        marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0)
        marker.points = [Point(x=float(c[0]), y=float(c[1]), z=float(c[2])) for c in centers]
        v = np.clip((centers[:, 2] + 4.0) / 3.0, 0.0, 1.0) if len(centers) else np.zeros(0)
        rgb = np.column_stack((np.maximum(0.12, 2.0 * v - 1.0), 1.0 - np.abs(v - 0.5),
                               np.minimum(1.0, 2.0 - 2.0 * v))) if len(centers) else np.zeros((0, 3))
        marker.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=1.0) for c in rgb]
        self.occ_pub.publish(marker)

    def _publish_nav_grid(self, centers, body_z):
        res = 0.1
        slab = centers[np.abs(centers[:, 2] - body_z) <= SLAB_HALF] if len(centers) else centers
        if self.map_tf is not None:
            R, t = self.map_tf
            pts = slab @ R.T + t if len(slab) else slab
        else:
            pts = slab
        msg = OccupancyGrid()
        msg.header.frame_id = MAP
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = res
        if len(pts):
            ix = np.floor(pts[:, 0] / res).astype(int)
            iy = np.floor(pts[:, 1] / res).astype(int)
            uniq = np.unique(np.column_stack((ix, iy)), axis=0)
            x0, y0 = int(uniq[:, 0].min()) - 1, int(uniq[:, 1].min()) - 1
            x1, y1 = int(uniq[:, 0].max()) + 2, int(uniq[:, 1].max()) + 2
            w, h = x1 - x0, y1 - y0
            data = np.full((h, w), -1, dtype=np.int8)
            data[uniq[:, 1] - y0, uniq[:, 0] - x0] = 100
            msg.info.width, msg.info.height = int(w), int(h)
            msg.info.origin.position.x = float(x0 * res)
            msg.info.origin.position.y = float(y0 * res)
            msg.data = data.ravel().tolist()
        else:
            msg.info.width, msg.info.height = 1, 1
            msg.info.origin.position.x, msg.info.origin.position.y = 0.0, 0.0
            msg.data = [-1]
        msg.info.origin.orientation.w = 1.0
        self.grid_pub.publish(msg)

    def publish_cloud(self):
        if not self.cloud_buf:
            return
        while self.cloud_buf and self.cloud_buf[0][0] < self.latest_stamp - CLOUD_WINDOW_NS:
            self.cloud_buf.popleft()
        if not self.cloud_buf:
            return
        xyz = np.concatenate([c[1] for c in self.cloud_buf])
        rgb = np.concatenate([c[2] for c in self.cloud_buf])
        keys = np.floor(xyz / CLOUD_VOXEL).astype(np.int64)
        hashed = keys[:, 0] * 1000003 + keys[:, 1] * 1000033 + keys[:, 2] * 1000037
        _, idx = np.unique(hashed, return_index=True)
        pts = np.zeros((len(idx), 4), dtype='<f4')
        pts[:, :3] = xyz[idx]
        pts.view('u4')[:, 3] = rgb[idx]
        msg = PointCloud2()
        h = Header()
        h.frame_id = ODOM
        h.stamp = self.get_clock().now().to_msg()
        msg.header = h
        msg.height = 1
        msg.width = len(idx)
        msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
        msg.point_step = 16
        msg.row_step = 16 * msg.width
        msg.data = pts.tobytes()
        self.cloud_pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--scene', type=Path, required=True)
    ap.add_argument('--period', type=float, default=0.30)
    opts, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ProbabilityMapNode(opts.scene, period=opts.period)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(json.dumps(node.counts, sort_keys=True), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
