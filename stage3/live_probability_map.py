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
from concurrent.futures import ThreadPoolExecutor
import json
import os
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
ODOM_TOPIC = '/stage3/provisional/odometry'
LIVE_TF = '/stage3/live_tf'
MIN_PEAK = 18
SLAB_HALF = 0.40          # planner obstacle slab thickness around the robot depth
CLOUD_WINDOW_NS = 60_000_000_000
CLOUD_VOXEL = 0.04
CLOUD_STRIDE = 400
FLS_FREE_MAX_RANGE = 6.0


class ProbabilityMapNode(Node):
    def __init__(self, scene: Path, *, period=0.30, dump: Path | None = None, dump_period=5.0, unknown_goal=None):
        super().__init__('b0_live_probability_map')
        cv2.setNumThreads(1)
        self.dump = Path(dump) if dump is not None else None
        self.dump_period = float(dump_period)
        self.last_dump = 0.0
        self.explorer = None
        if unknown_goal is not None:
            from nav_msgs.msg import Path as NavPath
            from b0.navigation.unknown_goal import UnknownGoal
            self.explorer = UnknownGoal((unknown_goal[0], -unknown_goal[1]), tracking_margin=.10)
            self.explore_pub = self.create_publisher(NavPath, '/b0/unknown_goal/path', 1)
            self.stereo_stamp = 0
            route = scene.with_name('live_route.json')
            self.checked_launch = json.loads(route.read_text()).get('checked_launch') if route.exists() else None
        self.last_truth = 0.0
        self.truth_samples = []
        self.layout = sonar_hardware.read_layout(str(scene))
        sensors = self.layout.sensors if self.explorer is not None else (self.layout.fls,)
        self.fans = {s.name: (s, fan_directions(s.beams, s.horizontal_fov),
                              *sonar_hardware.mount(s)) for s in sensors}
        self.sonar_stamps = dict.fromkeys(self.fans, 0)
        self.sonar_stats = {name: dict(frames=0, hits=0, rays=0) for name in self.fans}
        mounts, self.baseline = read_stereo_rig(scene)
        self.mount = mounts['left']
        self.volume = ProbabilityMap(check_isolation=True)
        self.origin = np.asarray(self.volume.origin, dtype=float)
        self.hi = self.origin + np.asarray(self.volume.shape, dtype=float) * 0.1 - 0.02
        self.lo = self.origin + 0.02
        if self.explorer is not None and self.checked_launch:
            # Historical stereo classification per map cell: unseen, bright only, ordinary.
            self.optical_support = np.zeros(self.volume.shape, dtype=np.uint8)
        self.epoch = 'live'

        self.poses = {}
        self.packets = {}
        self.pending = {}
        self.latest_stamp = 0
        self.map_tf = None            # (R, t) stage3_odom -> stage3_map
        self.last_body = None         # (stamp, p, q) latest odometry pose
        self.counts = dict(stereo=0, fls=0, stereo_frames=0, fls_frames=0,
                           stereo_dropped=0, fls_dropped=0, snapshots=0,
                           occupied=0, cube_points=0)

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
        for spec in sensors:
            self.create_subscription(Image, spec.topic,
                                     lambda m, name=spec.name: self.on_fls(name, m), qos(30))
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, qos(1000))
        # Simulator truth, recorded only for the offline map-vs-truth comparison.
        if self.explorer is None:
            self.create_subscription(Odometry, '/bluerov2/odometry', self.on_truth, qos(50))
        self.create_subscription(TFMessage, LIVE_TF, self.on_tf, qos(20))

        self.occ_pub = self.create_publisher(Marker, '/b0/occupied', 1)
        self.cloud_pub = self.create_publisher(PointCloud2, '/b0/cloud', 1)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/b0/probability_grid', 1)

        self.sample_pub = None
        if os.environ.get('B0_GLOBAL_RGB') == '1':
            self.sample_pub = self.create_publisher(PointCloud2, '/b0/stereo_samples', qos_profile_sensor_data)
            self.last_sample_ns = -1_000_000_000
        self.cloud_buf = deque()
        self.seen = {}                # accumulated display voxels (odom frame)
        self.last_cloud = 0.0
        self.last_snap = 0.0
        self.period = float(period)
        self.play_matcher = None
        self.play_k = None
        self.matcher_pool = ThreadPoolExecutor(max_workers=1) if self.explorer is not None else None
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

    def on_truth(self, msg):
        now = time.monotonic()
        if now - self.last_truth < 0.5 or self.last_body is None:
            return
        self.last_truth = now
        p = msg.pose.pose.position
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        # truth in the provisional-odometry frame: x=world_x+5.15, y=-world_y, z=-depth
        self.truth_samples.append(
            (stamp, p.x + 5.15, -p.y, -p.z,
             float(self.last_body[1][0]), float(self.last_body[1][1]), float(self.last_body[1][2])))
        if len(self.truth_samples) > 20000:
            del self.truth_samples[:5000]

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
            if self.matcher_pool is not None:
                # Full-resolution matching can take longer than one camera period.
                # Keep only one in flight so old images cannot starve sonar and planning.
                if any(channel and not payload[0].done()
                       for (_, channel), payload in self.pending.items()):
                    self.counts['stereo_dropped'] += 1
                    return
                packet = self.matcher_pool.submit(self._match_pair, packet, k)
            self._queue(stamp, 1, (packet, k))
        except (ValueError, KeyError):
            self.counts['stereo_dropped'] += 1

    def on_fls(self, name, msg):
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp <= 0:
            return
        scans = self.pending.get((stamp, 0), {})
        scans[name] = msg
        self._queue(stamp, 0, scans)

    def _queue(self, stamp, channel, payload):
        self.pending[(stamp, channel)] = payload
        self.counts['stereo' if channel else 'fls'] += 1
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
                    self.counts['stereo_dropped' if key[1] else 'fls_dropped'] += 1
                continue
            payload = self.pending.pop(key)
            if key[1] == 0:
                self._apply_fls(key[0], payload)
            else:
                self._apply_stereo(key[0], payload)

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

    def _match_pair(self, packet, k):
        # Only this worker owns the matcher. Integration stays in source order
        # on the ROS thread, after the pose interpolation window.
        left = rgb_decode(packet[('left', 'image')])
        right = rgb_decode(packet[('right', 'image')])
        fx, fy, cx, cy = k
        fb = fx * self.baseline
        if self.play_k != k:
            self.play_matcher = stereo_matcher(fb)
            self.play_k = k
        depth, _, _ = stereo_depth(left, right, fb, self.play_matcher)
        return left, right, depth

    def _apply_stereo(self, stamp, payload):
        packet, k = payload
        pose = self._pose_at(stamp)
        if pose is None:
            self.counts['stereo_dropped'] += 1
            return
        p, q = pose
        try:
            left, right, depth = (packet.result() if self.matcher_pool is not None
                                  else self._match_pair(packet, k))
            fb = k[0] * self.baseline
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
                if self.explorer is not None and self.checked_launch:
                    from sim_checked_launch import stereo_clutter
                    right_gray = cv2.cvtColor(right, cv2.COLOR_RGB2GRAY)
                    spots = stereo_clutter(gray, right_gray, u[inside], v[inside],
                                           fb / depth[v[inside], u[inside]])
                    np.maximum.at(self.optical_support.ravel(), self.volume.keys(xyz),
                                  np.where(spots, 1, 2).astype(np.uint8))
                self.volume.stereo(stamp, self.epoch, center, xyz, rotation.as_quat(),
                                   fb, intrinsics=np.asarray(k), gray=gray)
                self.stereo_stamp = stamp
                self.counts['stereo_frames'] += 1
                stride = max(1, len(xyz) // CLOUD_STRIDE)
                disp = xyz[::stride]
                rgb = colors[::stride].astype(np.uint32)
                words = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
                self.cloud_buf.append((stamp, disp, words))
        except Exception:
            self.counts['stereo_dropped'] += 1
            return

        # Optional display tap, after mapping. Reuse stereo points before display decimation.
        if (self.sample_pub is not None and len(xyz) and stamp - self.last_sample_ns >= 500_000_000
                and self.sample_pub.get_subscription_count()):
            self.last_sample_ns = stamp
            pts = np.zeros((len(xyz), 4), dtype='<f4')
            pts[:, :3] = xyz
            pts.view('u1')[:, 12:15] = colors[:, ::-1]
            self.sample_pub.publish(self._cloud_message(pts, stamp))

    def _apply_fls(self, stamp, scans):
        pose = self._pose_at(stamp)
        if pose is None:
            self.counts['fls_dropped'] += 1
            return
        p, q = pose
        rays, returns = [], []
        try:
            for name, msg in scans.items():
                spec, directions, offset, mount = self.fans[name]
                points = decode_fls(msg, spec, directions, min_peak=MIN_PEAK)
                center = p + q.apply(offset)
                hits = center + q.apply(mount.apply(points)) if len(points) else points
                returns.append(hits[self._inside(hits)])
                image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
                ends = projected_free_ends(
                    image, center, q, mount, directions, shape=(spec.bins, spec.beams),
                    min_range=spec.range_min, max_range=spec.range_max,
                    neighbor_bins=spec.neighbor_bins, limit_m=FLS_FREE_MAX_RANGE)
                rays.append((center, self._clip_to_volume(center, ends), max(.30, spec.range_min)))
            hits = np.vstack(returns)
            center, ends, blind = rays[0]
            self.volume.observe(stamp, self.epoch, center, hits, ends, sonar=True,
                                blind=blind, extra_rays=rays[1:])
            self.volume.record_center(stamp, self.epoch, p)
            for name, (center, ends, blind), points in zip(scans, rays, returns):
                self.sonar_stamps[name] = stamp
                stats = self.sonar_stats[name]
                stats['frames'] += 1
                stats['hits'] += len(points)
                stats['rays'] += int((np.linalg.norm(ends - center, axis=1) > blind).sum())
            self.counts['fls_frames'] += 1
            if len(hits):
                self.cloud_buf.append((stamp, hits.astype('<f4'),
                                       np.full(len(hits), 0xFFAD35, dtype=np.uint32)))
        except (ValueError, IndexError) as exc:
            self.counts['fls_dropped'] += 1
            if self.counts['fls_dropped'] == 1:
                self.get_logger().warning(f'Dropped sonar scan: {exc}')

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
        # Display: keep what has been confirmed so a moving local window never
        # makes the previously built grid vanish (same as the 12-16 demo).
        for c in centers:
            key = (int(round(c[0] / res)), int(round(c[1] / res)), int(round(c[2] / res)))
            self.seen[key] = (float(c[0]), float(c[1]), float(c[2]))
        while len(self.seen) > 200000:
            self.seen.pop(next(iter(self.seen)))
        display = np.asarray(list(self.seen.values()), dtype=float) if self.seen else np.zeros((0, 3))
        self.counts['cube_points'] = int(len(display))
        self._publish_occupied(display, res)
        self._publish_nav_grid(centers, p[2])
        if self.explorer is not None:
            self.publish_unknown_goal(grid)
        if self.dump is not None and time.monotonic() - self.last_dump >= self.dump_period:
            self.last_dump = time.monotonic()
            self.dump_full()

    def publish_unknown_goal(self, grid):
        """Use this run's odometry-frame sensor evidence only, never the display grid."""
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path as NavPath
        from b0.mapping.volume import Volume

        from live_unknown_goal import requested_goal
        from b0.navigation.unknown_goal import UnknownGoal

        goal = requested_goal(self.explorer.goal)
        if goal != self.explorer.goal:
            self.explorer = UnknownGoal(goal, tracking_margin=.10)
        stamp, p, _ = self.last_body
        observed = min(self.stereo_stamp, *self.sonar_stamps.values())
        coverage = None
        msg = NavPath()
        msg.header.frame_id = ODOM
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(observed, 10**9)
        status, path = 'awaiting_sensors', []
        if observed and 0 <= stamp - observed <= 1_500_000_000:
            # local_grid includes five cells of convolution support. Exclude
            # that rim and treat the exterior as unknown in CertifiedSpace.
            state = grid['state']
            if getattr(self, 'checked_launch', None):
                from sim_checked_launch import launch_conflicts, overlay
                lo = np.rint((grid['origin'] - self.volume.origin) / grid['resolution']).astype(int)
                box = tuple(slice(i, i+n) for i,n in zip(lo, state.shape))
                conflicts = launch_conflicts(grid, self.optical_support[box] != 1)
                state = overlay(state, grid['origin'], conflicts)
                print(json.dumps(dict(event='checked_launch', stamp=stamp, body=p.tolist(),
                                      added=int((state != grid['state']).sum()),
                                      weak_spots=int(((grid['weak_hits'] > 0) & ~conflicts).sum()))), flush=True)
            full = state[5:-5, 5:-5, 5:-5]
            # A rolling crop can be entirely observed while the goal is
            # beyond its edge. Its exterior is unknown, not a sealed wall.
            full = np.pad(full, 1, constant_values=-1)
            origin = grid['origin'] + .4
            # Reversing Y and Z moves the low corner to minus the high corner.
            origin[1:] += np.array(full.shape[1:]) * .1
            vol = Volume(full[:, ::-1, ::-1], origin * [1,-1,-1], .1, 'local_ned')
            status, path = self.explorer.plan(vol, p * [1,-1,-1])
            coverage = self.explorer.coverage
        for x, y, z in path:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = float(x), -float(y), -float(z)
            pose.pose.orientation.w = 1.
            msg.poses.append(pose)
        self.explore_pub.publish(msg)
        if self.dump is not None:
            # Display a measured slice only. Never treat it as a collision check.
            z = int(np.floor((p[2] - grid['origin'][2]) / grid['resolution']))
            cells = grid['state'][:, :, z]
            out = self.dump.with_name('unknown_state.json')
            tmp = out.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(stamp=stamp, status=status, body=p.tolist(),
                coverage=coverage, sonar=self.sonar_stats,
                goal=[goal[0], -goal[1]], path=[[x, -y] for x,y,_ in path],
                origin=grid['origin'][:2].tolist(), step=grid['resolution'],
                free=np.argwhere(cells == 0).tolist(), occupied=np.argwhere(cells == 1).tolist())))
            tmp.replace(out)
        print(json.dumps(dict(event='unknown_goal_plan', status=status, points=len(path),
                              source_ns=observed, pose_ns=stamp,
                              launch_free=coverage['free'] if coverage else None, free=int((grid['state'] == 0).sum()))), flush=True)

    def _map_frame_grid(self, full):
        """Measured 3-D navigation state (-1 unknown, 0 free, 1 occupied) in
        stage3_map: the odometry-frame volume moved by the live map correction."""
        origin = np.asarray(self.volume.origin, dtype=float)
        idx = np.argwhere(full != -1)
        if not len(idx):
            return None, None
        states = full[idx[:, 0], idx[:, 1], idx[:, 2]].astype(np.int8)
        pts = origin + (idx + 0.5) * 0.1
        if self.map_tf is not None:
            R, t = self.map_tf
            pts = pts @ R.T + t
        lo = np.floor(pts.min(axis=0) / 0.1) * 0.1
        hi = np.floor(pts.max(axis=0) / 0.1) * 0.1
        shape = tuple(int(v) for v in (np.round((hi - lo) / 0.1) + 1))
        ijk = np.floor((pts - lo) / 0.1).astype(int)
        grid = np.full(shape, -1, dtype=np.int8)
        np.maximum.at(grid, (ijk[:, 0], ijk[:, 1], ijk[:, 2]), states)
        return grid, lo

    def dump_full(self):
        """Whole-volume ProbabilityMap snapshot + truth/odometry samples."""
        try:
            full = self.volume.snapshot()
            occ = np.argwhere(full == 1)
            centers = np.asarray(self.volume.origin) + (occ + 0.5) * 0.1
            arr = np.asarray(self.truth_samples, dtype=np.float64).reshape(-1, 7)
            grid, grid_origin = None, None
            try:
                grid, grid_origin = self._map_frame_grid(full)
            except Exception:
                pass
            self.dump.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.dump.with_suffix('.tmp.npz')
            extra = ({'grid_state': grid, 'grid_origin': grid_origin, 'grid_step': 0.1}
                     if grid is not None else {})
            np.savez_compressed(tmp, centers=centers.astype('<f4'),
                                origin=np.asarray(self.volume.origin),
                                step=0.1, truth=arr, **extra)
            tmp.replace(self.dump)
            self.counts['full_occupied'] = int(len(centers))
        except Exception:
            pass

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
        self.cloud_pub.publish(self._cloud_message(pts))

    def _cloud_message(self, pts, stamp=None):
        msg = PointCloud2()
        h = Header()
        h.frame_id = ODOM
        if stamp is None:
            h.stamp = self.get_clock().now().to_msg()
        else:
            h.stamp.sec, h.stamp.nanosec = divmod(int(stamp), 1_000_000_000)
        msg.header = h
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                      for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
        msg.point_step = 16
        msg.row_step = 16 * msg.width
        msg.data = pts.tobytes()
        return msg


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--scene', type=Path, required=True)
    ap.add_argument('--period', type=float, default=0.30)
    ap.add_argument('--dump', type=Path, default=None,
                    help='periodically write the whole-volume snapshot + truth samples here')
    ap.add_argument('--dump-period', type=float, default=5.0)
    ap.add_argument('--unknown-goal', nargs=2, type=float)
    opts, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ProbabilityMapNode(opts.scene, period=opts.period,
                              dump=opts.dump, dump_period=opts.dump_period, unknown_goal=opts.unknown_goal)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(json.dumps(node.counts, sort_keys=True), flush=True)
        if node.matcher_pool is not None:
            node.matcher_pool.shutdown(cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
