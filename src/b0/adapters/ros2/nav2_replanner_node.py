"""Online Nav2 replanner for the live B0 map (base grid + live RTAB obstacles)."""
import argparse
import json
import math
import subprocess
import sys
import tempfile
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from geometry_msgs.msg import PoseStamped
from tf2_msgs.msg import TFMessage
from nav2_msgs.action import ComputePathToPose
from scipy.spatial.transform import Rotation
from scipy.ndimage import distance_transform_edt, binary_dilation

from b0.navigation.slab_filter import (confirm_slab_mask, filter_slab_mask,
                                       project_leaf_counts, project_leaf_max_metric,
                                       radius_outlier_filter)


def safe_mask(g, res, clearance):
    free = g == 0
    dist = distance_transform_edt(np.pad(free, 1), sampling=res)[1:-1, 1:-1]
    return free & (dist > clearance + math.sqrt(2) * res / 2)


def certify_depth_profile(cert, path_ned, zs):
    """Check every 3-D segment of a path plus its depth profile for clearance.

    ``path_ned`` holds (north, east) pairs in the planning volume's local_ned frame.
    """
    if zs is None or len(zs) != len(path_ned) or len(path_ned) < 2:
        return False, 0
    bad = sum(not cert.edge_free((a[0], a[1], za), (b[0], b[1], zb))
              for a, za, b, zb in zip(path_ned, zs, path_ned[1:], zs[1:]))
    return bad == 0, bad


class LiveNav2Replanner(Node):
    def __init__(self, args):
        super().__init__('b0_live_nav2_replanner')
        self.args = args
        self.log_path = Path(args.output)
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        b = np.load(args.base_map)
        self.base = np.asarray(b['grid'], dtype=np.int8)
        self.res = float(b['resolution'])
        self.origin = np.asarray(b['origin'][:2], dtype=float)
        corridor_radius = float(getattr(args, 'corridor_radius', 0.0) or 0.0)
        if corridor_radius > 0.0:
            # Keep the planned path inside the same circular safety corridor the
            # pilot enforces (anchor at stage3_map origin): mark cells beyond the
            # radius as occupied so Nav2/clearance planning can never choose a
            # wide detour that the pilot would abort on (survey_corridor_exceeded).
            wy = self.origin[1] + (np.arange(self.base.shape[0]) + .5) * self.res
            wx = self.origin[0] + (np.arange(self.base.shape[1]) + .5) * self.res
            outside = (wx[None, :] ** 2 + wy[:, None] ** 2) > corridor_radius ** 2
            masked = outside & (self.base == 0)
            self.base[masked] = 100
            print(f'corridor mask: radius={corridor_radius:.2f} m, blocked_cells={int(masked.sum())}',
                  flush=True)
        doc = json.loads(Path(args.initial_path).read_text())
        self.current_path = [(float(x), float(y)) for x, y in doc.get('path_xy', [])]
        self.goals = [(float(x), float(y)) for x, y in (doc.get('goals') or [])]
        if self.goals:
            self.goal = self.goals[0]
            self.goal_index = 0
        else:
            self.goal = self.current_path[-1] if self.current_path else None
            self.goal_index = 0
        self.goal_dwell_since = None
        self._goal_file_seen = None
        self.volume = None; self.cert_safe = None; self.cert = None
        self.zlo = self.zhi = 0; self.zvals = None
        self.depth_profile_3d = {'certified': False, 'uncertified_segments': 0}
        self.depth = None
        self.planner3d = None
        self.p3_next = 0.0
        self.p3_goal = None
        if getattr(args, 'volume', None):
            from b0.mapping.volume import Volume, CertifiedSpace
            self.volume = Volume.read(Path(args.volume))
            self.cert = CertifiedSpace(self.volume, args.clearance_3d)
            self.cert_safe = self.cert.safe
            self.cert_margin = distance_transform_edt(self.cert_safe, sampling=self.volume.step).astype(np.float32)
            res = self.volume.step
            self.zlo = max(0, int(round((args.min_depth - self.volume.origin[2]) / res)))
            self.zhi = min(self.volume.voxels.shape[2], int(round((args.max_depth - self.volume.origin[2]) / res)))
            self.zvals = self.volume.origin[2] + (np.arange(self.zlo, self.zhi) + .5) * res
        if getattr(args, 'planner_3d', False):
            if self.volume is None:
                raise ValueError('--planner-3d requires --volume')
            from b0.navigation.planner3d import Planner3D
            self.planner3d = Planner3D(
                self.volume, args.clearance_3d, preferred_depth=args.preferred_depth,
                z_min=args.min_depth, z_max=args.max_depth, max_slope=args.max_depth_slope)
            self.current_path = []
        self.current_path_z = self.apply_depth_profile(self.current_path)
        static_filter = int(getattr(args, 'static_filter_voxels', 2))
        if static_filter < 0:
            raise ValueError('static filter voxels cannot be negative')
        self.vol_occ_dilated = (binary_dilation(self.volume.voxels == 1, iterations=static_filter)
                                if self.volume is not None else None)
        self.slab_static_consistency_m = float(getattr(args, 'slab_static_consistency_m', 0.90))
        self.slab_static_min_component_cells = int(getattr(args, 'slab_static_min_component_cells', 16))
        self.slab_static_fraction_threshold = float(getattr(args, 'slab_static_fraction_threshold', 0.75))
        if self.slab_static_consistency_m < 0.:
            raise ValueError('slab static consistency distance cannot be negative')
        if self.slab_static_min_component_cells < 1:
            raise ValueError('slab static consistency component size must be >= 1')
        if not 0. < self.slab_static_fraction_threshold <= 1.:
            raise ValueError('slab static consistency fraction threshold must be in (0, 1]')
        self.vol_occ_distance_m = None
        if self.volume is not None and self.slab_static_consistency_m > 0.:
            occupied = self.volume.voxels == 1
            if occupied.any():
                self.vol_occ_distance_m = distance_transform_edt(
                    ~occupied, sampling=self.volume.step).astype(np.float32)
        self.live = None; self.live_wall = 0.
        self.prob = None; self.prob_wall = 0.
        self.prob_logged = False
        self.raw_octo = None; self.raw_octo_wall = 0.
        self.slab = None; self.slab_wall = 0.; self.slab_last_proc = 0.
        self.slab_confirm_frames = int(getattr(args, 'slab_confirm_frames', 2))
        self.slab_window_frames = int(getattr(args, 'slab_window_frames', 4))
        if self.slab_confirm_frames < 1 or self.slab_window_frames < self.slab_confirm_frames:
            raise ValueError('require 1 <= slab_confirm_frames <= slab_window_frames')
        self.slab_min_cell_leaves = int(getattr(args, 'slab_min_cell_leaves', 3))
        self.slab_min_neighbors = int(getattr(args, 'slab_min_neighbors', 1))
        self.slab_min_component_cells = int(getattr(args, 'slab_min_component_cells', 4))
        self.slab_require_current = bool(getattr(args, 'slab_require_current', True))
        self.slab_history = deque(maxlen=self.slab_window_frames)
        self.slab_confirmed = None
        self.slab_binary = getattr(args, 'slab_binary', None) or (
            Path(__file__).resolve().parents[4] / '.local/stage3-humble/root/opt/ros/humble/bin/project_octomap_slab')
        self.slab_error_logged = False
        self.tf_mo = None; self.tf_ob = None; self.pose_wall = 0.; self.pose = None
        self.goal_future = None; self.result_future = None
        self.pending_start = None; self.pending_goal = None
        self.last_request = 0.; self.want_since = None
        self.last_periodic = 0.
        self.pending_was_valid = False
        self.base_fallback_after = int(getattr(args, 'base_fallback_after_failures', 0))
        self.live_fallback = False
        self.consecutive_replan_failures = 0
        self.last_map_pub = 0.; self.last_path_pub = 0.; self.last_logged = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/stage3/nav/live_map', map_qos)
        self.path_pub = self.create_publisher(NavPath, '/stage3/nav/plan_path', 10)
        self.create_subscription(OccupancyGrid, '/stage3/map/octomap_grid', self.on_grid,
                                 qos_profile_sensor_data)
        # ProbabilityMap live obstacles (same evidence rules as the 12-16 demo):
        # when this topic is fresh it replaces RTAB's OctoMap/2D grid overlay.
        self.create_subscription(OccupancyGrid, '/b0/probability_grid', self.on_probability_grid,
                                 qos_profile_sensor_data)
        if getattr(args, 'live_3d_slab', False):
            from octomap_msgs.msg import Octomap
            self.create_subscription(Octomap, '/stage3/map/octomap_full', self.on_octomap,
                                     qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/stage3/live_tf', self.on_tf,
                                 qos_profile_sensor_data)
        self.client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.timer = self.create_timer(0.1, self.tick)
        self._event('replanner_started', initial_points=len(self.current_path),
                    goal=list(self.goal) if self.goal else None)

    def _event(self, name, **data):
        rec = dict(event=name, wall=time.time(), **data)
        with self.log_path.open('a') as f:
            f.write(json.dumps(rec) + '\n')

    def on_octomap(self, msg):
        if (msg.header.frame_id != 'stage3_map' or msg.id != 'ColorOcTree' or msg.binary
                or not len(msg.data) or not math.isfinite(msg.resolution) or msg.resolution <= 0.):
            return
        self.raw_octo = (float(msg.resolution), msg.data.tobytes())
        self.raw_octo_wall = time.monotonic()

    def process_octomap_slab(self, now):
        if (not getattr(self.args, 'live_3d_slab', False) or self.raw_octo is None
                or now - self.raw_octo_wall > 2.5 or now - self.slab_last_proc < 1.0):
            return
        self.slab_last_proc = now
        res, payload = self.raw_octo
        depth = float(getattr(self.args, 'depth', 2.20))
        # Follow the robot's current depth so the obstacle slab is always the
        # layer the ROV must pass through, not a fixed depth plane.
        if (self.depth is not None and 0.0 < self.depth < 10.0
                and time.monotonic() - self.pose_wall <= 2.0):
            depth = float(self.depth)
        half = float(getattr(self.args, 'half_height', 0.40))
        try:
            with tempfile.NamedTemporaryFile(prefix='live-octo-', suffix='.bin', delete=False) as f:
                f.write(payload)
                name = f.name
            proc = subprocess.run([str(self.slab_binary), str(res), name,
                                   str(-(depth + half)), str(-(depth - half))],
                                  capture_output=True, text=True, timeout=4.0)
            Path(name).unlink(missing_ok=True)
            if proc.returncode != 0:
                raise RuntimeError(proc.stderr.strip()[:200])
            rows = [tuple(map(float, line.split())) for line in proc.stdout.splitlines() if line.strip()]
            vol = self.volume
            kept = []
            for row in rows:
                x, y, z, s = row
                distance_m = float('inf')
                # Ignore leaves that already exist as static occupied volume in
                # the base 3D map; only genuinely new/dynamic obstacles remain.
                if vol is not None:
                    org = vol.origin; step = vol.step; shape = vol.voxels.shape
                    vx = int(math.floor((x - org[0]) / step))
                    vy = int(math.floor((-y - org[1]) / step))
                    vz = int(math.floor((-z - org[2]) / step))
                    if 0 <= vx < shape[0] and 0 <= vy < shape[1] and 0 <= vz < shape[2]:
                        if bool(self.vol_occ_dilated[vx, vy, vz]):
                            continue
                        if self.vol_occ_distance_m is not None:
                            distance_m = float(self.vol_occ_distance_m[vx, vy, vz])
                ignore_r = float(getattr(self.args, 'slab_pose_ignore_radius', 0.0))
                if (ignore_r > 0. and self.pose is not None
                        and math.hypot(x - self.pose[0], y - self.pose[1]) < ignore_r):
                    continue
                kept.append((x, y, z, s, distance_m))
            kept = radius_outlier_filter(
                kept, getattr(self.args, 'slab_ror_radius', 0.20),
                getattr(self.args, 'slab_ror_min_neighbors', 25),
                getattr(self.args, 'slab_ror_passes', 2))
            counts = project_leaf_counts(kept, self.base.shape, self.origin, self.res)
            static_distance = (project_leaf_max_metric(
                kept, self.base.shape, self.origin, self.res, metric_index=4)
                if self.vol_occ_distance_m is not None else None)
            mask = filter_slab_mask(
                counts, min_cell_leaves=self.slab_min_cell_leaves,
                min_neighbors=self.slab_min_neighbors,
                min_component_cells=self.slab_min_component_cells,
                static_distance_m=static_distance,
                static_consistency_m=self.slab_static_consistency_m,
                static_min_component_cells=self.slab_static_min_component_cells,
                static_fraction_threshold=self.slab_static_fraction_threshold)
            self.slab = rows
            self.slab_history.append(mask)
            self.slab_confirmed = confirm_slab_mask(
                self.slab_history, self.slab_confirm_frames, self.slab_require_current)
            self.slab_wall = time.monotonic()
            if not self.slab_error_logged:
                self._event('octomap_slab_ready', leaves=len(rows),
                            leaves_after_static=len(kept),
                            raw_mask_cells=int((counts > 0).sum()),
                            mask_cells=int(mask.sum()),
                            confirmed_cells=int(self.slab_confirmed.sum()),
                            history=len(self.slab_history),
                            min_cell_leaves=self.slab_min_cell_leaves,
                            min_neighbors=self.slab_min_neighbors,
                            min_component_cells=self.slab_min_component_cells,
                            static_consistency_m=self.slab_static_consistency_m,
                            static_min_component_cells=self.slab_static_min_component_cells,
                            static_fraction_threshold=self.slab_static_fraction_threshold,
                            require_current=self.slab_require_current)
        except Exception as exc:
            if not self.slab_error_logged:
                self._event('octomap_slab_error', error=str(exc))
                self.slab_error_logged = True

    def on_grid(self, msg):
        if msg.header.frame_id != 'stage3_map' or not msg.info.width * msg.info.height:
            return
        vals = np.frombuffer(bytes(msg.data), dtype=np.int8).reshape(
            msg.info.height, msg.info.width).copy()
        self.live = (msg.info.origin.position.x, msg.info.origin.position.y,
                     float(msg.info.resolution), vals)
        self.live_wall = time.monotonic()

    def on_probability_grid(self, msg):
        if msg.header.frame_id != 'stage3_map' or not msg.info.width * msg.info.height:
            return
        vals = np.frombuffer(bytes(msg.data), dtype=np.int8).reshape(
            msg.info.height, msg.info.width).copy()
        self.prob = (msg.info.origin.position.x, msg.info.origin.position.y,
                     float(msg.info.resolution), vals)
        self.prob_wall = time.monotonic()
        if not self.prob_logged:
            self.prob_logged = True
            self._event('probability_grid_received', cells=int((vals >= 50).sum()),
                        width=int(msg.info.width), height=int(msg.info.height))

    def probability_fresh(self):
        return self.prob is not None and time.monotonic() - self.prob_wall <= 2.0

    def on_tf(self, msg):
        for tf in msg.transforms:
            key = (tf.header.frame_id, tf.child_frame_id)
            if key not in (('stage3_map', 'stage3_odom'), ('stage3_odom', 'stage3_base_link')):
                continue
            t = tf.transform.translation; q = tf.transform.rotation
            tr = np.array([t.x, t.y, t.z], dtype=float)
            R = Rotation.from_quat([q.x, q.y, q.z, q.w])
            if key == ('stage3_map', 'stage3_odom'):
                self.tf_mo = (R, tr)
            else:
                self.tf_ob = (R, tr)
        if self.tf_mo and self.tf_ob:
            R, t = self.tf_mo
            R2, t2 = self.tf_ob
            position = R.apply(t2) + t
            self.pose = tuple(position[:2])
            # stage3_map is Z-up: map z = -depth.
            self.depth = float(-position[2])
            self.pose_wall = time.monotonic()

    def live_unsafe_fallback_reason(self, nav_safe):
        if self.live_fallback or self.base_fallback_after <= 0:
            return None
        base_nav_safe = safe_mask(self.base, self.res,
                                  min(0.20, float(self.args.clearance)))
        if (self.pose is not None
                and not self.point_safe(nav_safe, self.pose)
                and self.point_safe(base_nav_safe, self.pose)):
            return 'pose_unsafe_live'
        return None

    def fallback_to_base(self, reason, live_grid=None):
        extra = None
        if live_grid is not None and self.pose is not None:
            px, py = self.pose
            ix = int(math.floor((px - self.origin[0]) / self.res))
            iy = int(math.floor((py - self.origin[1]) / self.res))
            rc = max(1, int(math.ceil(1.0 / self.res)))
            x0 = max(0, ix - rc); x1 = min(live_grid.shape[1], ix + rc + 1)
            y0 = max(0, iy - rc); y1 = min(live_grid.shape[0], iy + rc + 1)
            sub = live_grid[y0:y1, x0:x1] != self.base[y0:y1, x0:x1]
            ys, xs = np.nonzero(sub)
            if len(xs):
                wx = self.origin[0] + (x0 + xs + .5) * self.res
                wy = self.origin[1] + (y0 + ys + .5) * self.res
                d = np.hypot(wx - px, wy - py)
                k = int(np.argmin(d))
                extra = {'live_extra_cells_near_pose': int(len(xs)),
                         'live_extra_nearest_xy': [round(float(wx[k]), 3),
                                                   round(float(wy[k]), 3)],
                         'live_extra_nearest_dist_m': round(float(d[k]), 3)}
        self.live_fallback = True
        payload = dict(reason=reason, failures=self.consecutive_replan_failures,
                       pose=[round(float(v), 3) for v in self.pose] if self.pose else None)
        if extra:
            payload.update(extra)
        self._event('nav2_base_fallback', **payload)
        self.publish_map(self.base.copy())
        self.last_map_pub = time.monotonic()

    def combined(self):
        g = self.base.copy()
        if self.args.no_live_overlay or self.live_fallback:
            return g
        if self.probability_fresh():
            # Clean ProbabilityMap obstacle slab (same evidence rules as the
            # 12-16 demo); replaces RTAB's OctoMap/2D grid live overlay.
            ox, oy, r, vals = self.prob
            ys, xs = np.nonzero(vals >= 50)
            if len(xs):
                wx = ox + (xs + .5) * r; wy = oy + (ys + .5) * r
                ix = np.floor((wx - self.origin[0]) / self.res).astype(int)
                iy = np.floor((wy - self.origin[1]) / self.res).astype(int)
                ok = (ix >= 0) & (ix < g.shape[1]) & (iy >= 0) & (iy < g.shape[0])
                g[iy[ok], ix[ok]] = 100
            return g
        if getattr(self.args, 'live_3d_slab', False):
            if self.slab_confirmed is not None and time.monotonic() - self.slab_wall <= 3.0:
                g[self.slab_confirmed] = 100
            ignore_r = float(getattr(self.args, 'slab_pose_ignore_radius', 0.0))
            if ignore_r > 0. and self.pose is not None:
                px, py = self.pose
                ix = int(math.floor((px - self.origin[0]) / self.res))
                iy = int(math.floor((py - self.origin[1]) / self.res))
                rc = max(1, int(math.ceil(ignore_r / self.res)))
                x0 = max(0, ix - rc); x1 = min(g.shape[1], ix + rc + 1)
                y0 = max(0, iy - rc); y1 = min(g.shape[0], iy + rc + 1)
                if x0 < x1 and y0 < y1:
                    wx = self.origin[0] + (np.arange(x0, x1) + .5) * self.res
                    wy = self.origin[1] + (np.arange(y0, y1) + .5) * self.res
                    near = ((wx[None, :] - px) ** 2 + (wy[:, None] - py) ** 2
                            < ignore_r * ignore_r)
                    clear = near & (self.base[y0:y1, x0:x1] == 0)
                    sub = g[y0:y1, x0:x1]
                    sub[clear] = 0
            return g
        if self.live is not None and time.monotonic() - self.live_wall <= 2.0:
            ox, oy, r, vals = self.live
            ys, xs = np.nonzero(vals >= 50)
            if len(xs):
                wx = ox + (xs + .5) * r; wy = oy + (ys + .5) * r
                ix = np.floor((wx - self.origin[0]) / self.res).astype(int)
                iy = np.floor((wy - self.origin[1]) / self.res).astype(int)
                ok = (ix >= 0) & (ix < g.shape[1]) & (iy >= 0) & (iy < g.shape[0])
                g[iy[ok], ix[ok]] = 100
        return g

    def depth_profile(self, path):
        if self.volume is None or self.cert_safe is None or len(path) < 2:
            return None
        res = self.volume.step; org = self.volume.origin
        shape = self.volume.voxels.shape
        L = self.zhi - self.zlo
        if L <= 0:
            return None
        zvals = self.zvals
        cells = []
        penalties = []
        for x, y in path:
            ix = int(math.floor((x - org[0]) / res))
            iy = int(math.floor((-y - org[1]) / res))
            if not (0 <= ix < shape[0] and 0 <= iy < shape[1]):
                return None
            srow = self.cert_safe[ix, iy, self.zlo:self.zhi]
            if not srow.any():
                return None
            cells.append(srow)
            # Allow tracking error over one lookahead (0.25 m). Prefer interior
            # layers without removing narrow but certified passages.
            margin = self.cert_margin[ix, iy, self.zlo:self.zhi]
            penalties.append(3.0 * np.maximum(0., .25 - margin))
        n = len(path)
        INF = 1e9
        pref = float(self.args.preferred_depth)
        for slope in (self.args.max_depth_slope, 2.0, 5.0, 100.0):
            cost = np.full((n, L), INF); par = np.full((n, L), -1, dtype=int)
            for j in range(L):
                if cells[0][j]:
                    cost[0, j] = abs(zvals[j] - pref) + penalties[0][j]
            for i in range(1, n):
                dist = math.hypot(path[i][0] - path[i-1][0], path[i][1] - path[i-1][1])
                maxdz = slope * dist + 1e-9
                prev_row = cost[i-1]
                row = cells[i]
                for j in range(L):
                    if not row[j]:
                        continue
                    dz = np.abs(zvals - zvals[j])
                    prev = prev_row + np.where(dz <= maxdz, dz, INF)
                    # A jump between two safe cells can still cross an uncertified
                    # voxel; only accept transitions that stay inside CertifiedSpace.
                    for k in np.argsort(prev):
                        k = int(k)
                        if prev[k] >= INF:
                            break
                        if self.cert.edge_free(
                                (path[i-1][0], -path[i-1][1], zvals[k]),
                                (path[i][0], -path[i][1], zvals[j])):
                            cost[i, j] = prev[k] + abs(zvals[j] - pref) + penalties[i][j]
                            par[i, j] = k
                            break
            if cost[-1].min() < INF:
                j = int(np.argmin(cost[-1]))
                prof = []
                for i in range(n - 1, -1, -1):
                    prof.append(float(zvals[j]))
                    if i > 0:
                        j = par[i, j]
                prof.reverse()
                return prof
        return None

    def apply_depth_profile(self, path):
        """Attach a 3-D depth profile only when every published segment is certified."""
        self.depth_profile_3d = {'certified': False, 'uncertified_segments': 0}
        if self.volume is None:
            return None
        zs = self.depth_profile(path)
        if zs is None:
            return None
        ok, bad = certify_depth_profile(self.cert, [(x, -y) for x, y in path], zs)
        self.depth_profile_3d = {'certified': ok, 'uncertified_segments': bad}
        if not ok:
            self._event('depth_profile_rejected', points=len(path),
                        uncertified_segments=bad)
            return None
        return zs

    def publish_map(self, g):
        m = OccupancyGrid()
        m.header.frame_id = 'stage3_map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        m.info.width, m.info.height = int(g.shape[1]), int(g.shape[0])
        m.info.origin.position.x, m.info.origin.position.y = map(float, self.origin)
        m.info.origin.orientation.w = 1.
        m.data = g.ravel().tolist()
        self.map_pub.publish(m)

    def publish_path(self):
        m = NavPath()
        m.header.frame_id = 'stage3_map'
        m.header.stamp = self.get_clock().now().to_msg()
        zs = self.current_path_z if self.current_path_z and len(self.current_path_z) == len(self.current_path) else None
        for k, (x, y) in enumerate(self.current_path):
            p = PoseStamped()
            p.header.frame_id = 'stage3_map'
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.position.z = float(-zs[k]) if zs is not None else 0.0
            p.pose.orientation.w = 1.
            m.poses.append(p)
        self.path_pub.publish(m)

    def point_safe(self, safe, p):
        ix = int(math.floor((p[0] - self.origin[0]) / self.res))
        iy = int(math.floor((p[1] - self.origin[1]) / self.res))
        return 0 <= iy < safe.shape[0] and 0 <= ix < safe.shape[1] and bool(safe[iy, ix])

    def plan_valid(self, safe, path):
        if len(path) < 2:
            return False
        if self.pose is not None:
            cur = self.pose
            best = None
            for i, (a, b) in enumerate(zip(path, path[1:])):
                dx, dy = b[0] - a[0], b[1] - a[1]
                den = dx * dx + dy * dy
                t = 0.0 if den <= 1e-12 else max(0.0, min(1.0, ((cur[0] - a[0]) * dx +
                                                                  (cur[1] - a[1]) * dy) / den))
                proj = (a[0] + t * dx, a[1] + t * dy)
                d = math.dist(cur, proj)
                if best is None or d < best[0]:
                    best = (d, i, t, proj)
            if best is None or best[0] > 0.90:
                return False
            _, idx, t, proj = best
            a, b = path[idx], path[idx + 1]
            checks = []
            if t < 1.0:
                checks.append((proj, b))
            checks.extend(zip(path[idx + 1:], path[idx + 1:][1:]))
            if not checks:
                checks = [(path[-2], path[-1])]
            for p0, p1 in checks:
                n = max(1, int(math.ceil(math.dist(p0, p1) / (self.res / 2))))
                if not all(self.point_safe(safe, (p0[0] + (p1[0] - p0[0]) * k / n,
                                                  p0[1] + (p1[1] - p0[1]) * k / n))
                           for k in range(n + 1)):
                    return False
            return True
        if not all(self.point_safe(safe, p) for p in path):
            return False
        for a, b in zip(path, path[1:]):
            n = max(1, int(math.ceil(math.dist(a, b) / (self.res / 2))))
            if not all(self.point_safe(safe, (a[0] + (b[0] - a[0]) * k / n,
                                              a[1] + (b[1] - a[1]) * k / n))
                       for k in range(n + 1)):
                return False
        return True

    def send_request(self, start, path_valid):
        self.pending_start, self.pending_goal = start, self.goal
        self.pending_was_valid = path_valid
        goal = ComputePathToPose.Goal()
        s = PoseStamped(); s.header.frame_id = 'stage3_map'
        s.pose.position.x, s.pose.position.y = start[0], start[1]; s.pose.orientation.w = 1.
        e = PoseStamped(); e.header.frame_id = 'stage3_map'
        e.pose.position.x, e.pose.position.y = self.goal[0], self.goal[1]; e.pose.orientation.w = 1.
        goal.start, goal.goal = s, e
        goal.use_start, goal.planner_id = True, 'GridBased'
        self.goal_future = self.client.send_goal_async(goal)
        self.last_request = time.monotonic()
        self._event('nav2_goal_sent', start=list(start), goal=list(self.goal),
                    path_valid=path_valid, path_points=len(self.current_path))

    def poll_goal_override(self):
        """Allow the manual web page to set a new map-frame goal (/manual/goal)."""
        # Only honour the override during a manual -> auto handover.
        if not (Path('/manual') / 'auto').exists():
            return
        path = Path('/manual/goal')
        try:
            mtime = path.stat().st_mtime_ns
        except OSError:
            return
        if mtime == self._goal_file_seen:
            return
        self._goal_file_seen = mtime
        try:
            gx, gy = (float(v) for v in json.loads(path.read_text()))
        except (OSError, ValueError, TypeError):
            return
        self.goals = [(gx, gy)]
        self.goal_index = 0
        self.goal = (gx, gy)
        self.current_path = []
        self.current_path_z = None
        self.want_since = None
        self.goal_dwell_since = None
        self.last_periodic = 0.0
        self.consecutive_replan_failures = 0
        self.p3_next = 0.0
        self._event('nav2_goal_override', goal=[gx, gy])

    def update_planner3d_dynamic(self, g):
        """Feed live dynamic obstacles (slab / live grid overlay) into the 3-D planner."""
        p = self.planner3d
        if p is None or self.volume is None:
            return
        shape = p.safe.shape
        extra = (g == 100) & (self.base == 0)
        dyn = np.zeros(shape[:2], dtype=bool)
        iy, ix = np.nonzero(extra)
        if len(ix):
            wx = self.origin[0] + (ix + 0.5) * self.res
            wy = self.origin[1] + (iy + 0.5) * self.res
            org = self.volume.origin
            step = self.volume.step
            vx = np.floor((wx - org[0]) / step).astype(int)
            vy = np.floor((-wy - org[1]) / step).astype(int)
            ok = (vx >= 0) & (vx < shape[0]) & (vy >= 0) & (vy < shape[1])
            dyn[vx[ok], vy[ok]] = True
        if dyn.any():
            dist = distance_transform_edt(~dyn, sampling=step)
            threshold = float(self.args.clearance_3d) + math.sqrt(3.0) * step
            p.dynamic_blocked = dist <= threshold
        else:
            p.dynamic_blocked = None

    def tick_planner3d(self, now):
        """Joint 3-D A* path source (replaces Nav2 2-D path + depth-profile DP)."""
        if not self.probability_fresh():
            self.process_octomap_slab(now)
        g = self.combined()
        self.update_planner3d_dynamic(g)
        if now - self.last_map_pub >= 0.15:
            self.publish_map(g)
            self.last_map_pub = now
        if now - self.last_path_pub >= 0.5:
            self.publish_path()
            self.last_path_pub = now
        pose_fresh = (self.pose is not None and time.monotonic() - self.pose_wall <= 0.6)
        if not pose_fresh or self.goal is None:
            return
        if math.dist(self.pose, self.goal) < 0.20:
            if self.goal_index + 1 < len(self.goals):
                now_goal = time.monotonic()
                if self.goal_dwell_since is None:
                    self.goal_dwell_since = now_goal
                elif now_goal - self.goal_dwell_since >= 0.8:
                    self.goal_index += 1
                    self.goal = self.goals[self.goal_index]
                    self.current_path = []
                    self.current_path_z = None
                    self.p3_goal = None
                    self.p3_next = 0.0
                    self.goal_dwell_since = None
                    self._event('nav2_goal_switched', index=self.goal_index,
                                goal=list(self.goal))
                    self.publish_path()
                return
            self.goal_dwell_since = None
            return
        self.goal_dwell_since = None
        have_path = bool(self.current_path and self.current_path_z
                         and len(self.current_path) >= 2)
        if have_path and self.p3_goal == self.goal and now < self.p3_next:
            return
        if now < self.p3_next:
            return
        self.p3_next = now + float(getattr(self.args, 'planner_3d_period', 5.0))
        depth = self.depth if (self.depth is not None and 0.0 < self.depth < 10.0) \
            else self.args.preferred_depth
        # stage3_map -> local_ned: east = -map y.
        start = (float(self.pose[0]), float(-self.pose[1]), float(depth))
        goal = (float(self.goal[0]), float(-self.goal[1]), float(self.args.preferred_depth))
        t0 = time.monotonic()
        path3 = self.planner3d.plan(
            start, goal, max_expansions=int(getattr(self.args, 'planner_3d_expansions', 800000)))
        took = round(time.monotonic() - t0, 2)
        if len(path3) >= 2:
            pts = [(float(q[0]), float(-q[1])) for q in path3]  # back to stage3_map
            zs = [float(q[2]) for q in path3]
            ok, bad = certify_depth_profile(self.cert, [(q[0], q[1]) for q in path3], zs)
            if ok:
                self.current_path = pts
                self.current_path_z = zs
                self.p3_goal = self.goal
                self.depth_profile_3d = {'certified': True, 'uncertified_segments': 0}
                self._event('planner3d_plan_ok', points=len(pts),
                            length_m=round(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), 3),
                            depth_min=round(min(zs), 3), depth_max=round(max(zs), 3),
                            certified=True, took_s=took,
                            start=list(start), goal=list(self.goal))
                self.publish_path()
            else:
                self._hold_after_planner3d_failure('planner3d_rejected', points=len(pts),
                                                  uncertified_segments=bad, took_s=took)
        else:
            self._hold_after_planner3d_failure('planner3d_plan_failed', took_s=took,
                                              start=list(start), goal=list(self.goal))

    def _hold_after_planner3d_failure(self, event, **data):
        """A blocked corridor (e.g. live dynamic obstacle) makes the robot hold
        until the next 3-D plan succeeds instead of following a stale path."""
        dyn = self.planner3d.dynamic_blocked if self.planner3d is not None else None
        self._event(event, dynamic_blocked_cells=int(dyn.sum()) if dyn is not None else 0,
                    **data)
        if self.current_path or self.current_path_z:
            self.current_path = []
            self.current_path_z = None
            self.depth_profile_3d = {'certified': False, 'uncertified_segments': 0}
            self.publish_path()

    def tick(self):
        now = time.monotonic()
        self.poll_goal_override()
        if self.planner3d is not None:
            self.tick_planner3d(now)
            return
        if not self.probability_fresh():
            self.process_octomap_slab(now)
        g = self.combined()
        safe = safe_mask(g, self.res, self.args.clearance)
        if now - self.last_map_pub >= 0.15:
            self.publish_map(g)
            self.last_map_pub = now
        if now - self.last_path_pub >= 0.5:
            self.publish_path()
            self.last_path_pub = now
        # Poll pending action futures non-blocking.
        if self.goal_future is not None and self.goal_future.done():
            handle = self.goal_future.result()
            self.goal_future = None
            if handle and handle.accepted:
                self.result_future = handle.get_result_async()
                self._event('nav2_goal_accepted', start=list(self.pending_start),
                            goal=list(self.pending_goal))
            else:
                self._event('nav2_goal_rejected', start=list(self.pending_start),
                            goal=list(self.pending_goal))
                self.current_path = []
        if self.result_future is not None and self.result_future.done():
            res = self.result_future.result()
            self.result_future = None
            status = int(res.status)
            pts = [(float(p.pose.position.x), float(p.pose.position.y))
                   for p in res.result.path.poses] if res.result else []
            if status == 4 and len(pts) >= 2:
                self.consecutive_replan_failures = 0
                self.current_path = pts
                self.current_path_z = self.apply_depth_profile(pts)
                self.want_since = None
                self._event('nav2_replan_ok', status=status, points=len(pts),
                            length_m=round(sum(math.dist(a, b) for a, b in zip(pts, pts[1:])), 3),
                            depth_profile=bool(self.current_path_z),
                            depth_min=round(min(self.current_path_z), 3) if self.current_path_z else None,
                            depth_max=round(max(self.current_path_z), 3) if self.current_path_z else None,
                            depth_profile_3d_certified=self.depth_profile_3d['certified'],
                            depth_profile_uncertified_segments=self.depth_profile_3d['uncertified_segments'],
                            start=list(pts[0]), goal=list(pts[-1]))
                self.publish_path()
            else:
                self._event('nav2_replan_failed', status=status, points=len(pts),
                            kept_path=bool(self.pending_was_valid and self.current_path))
                if not self.pending_was_valid:
                    self.current_path = []
                    self.current_path_z = None
                    self.publish_path()
                if not self.live_fallback:
                    self.consecutive_replan_failures += 1
                    if (self.base_fallback_after > 0
                            and self.consecutive_replan_failures >= self.base_fallback_after):
                        self.fallback_to_base('planning_failures', g)
        pose_fresh = (self.pose is not None and time.monotonic() - self.pose_wall <= 0.6)
        if not (self.client.server_is_ready() and pose_fresh and self.goal is not None):
            return
        if self.goal_future is not None or self.result_future is not None:
            return
        if math.dist(self.pose, self.goal) < 0.20:
            # The pilot latches its own goal hold inside 0.15 m; asking Nav2
            # for a one-point path at the goal is not a planning failure.
            if self.goal_index + 1 < len(self.goals):
                now_goal = time.monotonic()
                if self.goal_dwell_since is None:
                    self.goal_dwell_since = now_goal
                if now_goal - self.goal_dwell_since >= 0.8:
                    self.goal_index += 1
                    self.goal = self.goals[self.goal_index]
                    self.current_path = []
                    self.current_path_z = None
                    self.want_since = None
                    self.last_periodic = 0.
                    self.goal_dwell_since = None
                    self.consecutive_replan_failures = 0
                    self._event('nav2_goal_switched', index=self.goal_index,
                                goal=list(self.goal))
                    self.publish_path()
                else:
                    self.want_since = None
                    return
            else:
                self.want_since = None
                return
        else:
            self.goal_dwell_since = None
        nav_safe = safe_mask(g, self.res, min(0.20, float(self.args.clearance)))
        fallback_reason = self.live_unsafe_fallback_reason(nav_safe)
        if fallback_reason is not None:
            self.fallback_to_base(fallback_reason, g)
            g = self.base.copy()
            safe = safe_mask(g, self.res, self.args.clearance)
            nav_safe = safe_mask(g, self.res, min(0.20, float(self.args.clearance)))
        if not self.point_safe(nav_safe, self.pose):
            # Outside the mapped navigable area (e.g. still on the entry apron);
            # keep following the initial path until the robot enters the map.
            self.want_since = None
            return
        start = (float(self.pose[0]), float(self.pose[1]))
        if (self.args.replan_period > 0 and self.current_path
                and now - self.last_periodic >= max(0.8, self.args.replan_period)):
            self.last_periodic = now
            self.publish_map(g); self.last_map_pub = now
            self._event('nav2_periodic_replan', start=list(start), path_points=len(self.current_path))
            self.send_request(start, True)
            return
        valid = self.plan_valid(safe, self.current_path) if self.current_path else False
        if valid:
            self.want_since = None
            return
        if now - self.last_request < 0.5:
            return
        if self.want_since is None:
            self.want_since = now
            self.publish_map(g)
            self.last_map_pub = now
            return
        if now - self.want_since < 0.25:
            return
        self.publish_map(g)
        self.last_map_pub = now
        self.want_since = None
        self.send_request(start, valid)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--base-map', required=True)
    ap.add_argument('--initial-path', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--clearance', type=float, default=.30)
    ap.add_argument('--corridor-radius', type=float, default=0.0,
                    help='mask base-map cells farther than this radius from stage3_map origin (0=off)')
    ap.add_argument('--replan-period', type=float, default=0.0)
    ap.add_argument('--base-fallback-after-failures', type=int, default=0,
                    help='fallback to base map only after this many consecutive planning failures (0=off)')
    ap.add_argument('--no-live-overlay', action='store_true', help='do not overlay live 2D RTAB grid on the base map')
    ap.add_argument('--live-3d-slab', action=argparse.BooleanOptionalAction, default=True,
                    help='overlay live 3D OctoMap occupied leaves in a robot-depth slab '
                         '(default; the 2-D RTAB grid is a full-height projection and must not be used as obstacles)')
    ap.add_argument('--depth', type=float, default=2.20)
    ap.add_argument('--half-height', type=float, default=0.40)
    ap.add_argument('--slab-binary', default=None)
    ap.add_argument('--volume', default=None, help='wide_04 planning_volume.npz for depth profile')
    ap.add_argument('--clearance-3d', type=float, default=.55)
    ap.add_argument('--planner-3d', action='store_true',
                    help='plan (x,y,z) jointly with the 3-D A* over the certified volume instead of the 2-D Nav2 path + depth-profile DP')
    ap.add_argument('--planner-3d-period', type=float, default=5.0,
                    help='seconds between 3-D replans (planner-3d mode)')
    ap.add_argument('--planner-3d-expansions', type=int, default=800000,
                    help='max A* expansions per 3-D plan')
    ap.add_argument('--static-filter-voxels', type=int, default=2,
                    help='dilate static occupied volume to filter live slab leaves near static structures')
    ap.add_argument('--slab-confirm-frames', type=int, default=2,
                    help='minimum recent slab frames a dynamic cell must appear in before blocking')
    ap.add_argument('--slab-window-frames', type=int, default=4,
                    help='number of recent slab frames in temporal consistency window')
    ap.add_argument('--slab-min-cell-leaves', type=int, default=3,
                    help='minimum projected slab leaves per 2-D cell')
    ap.add_argument('--slab-pose-ignore-radius', type=float, default=0.0,
                    help='ignore live slab leaves within this XY radius of the robot pose')
    ap.add_argument('--slab-ror-radius', type=float, default=0.20,
                    help='3-D radius-outlier filter radius for live slab leaves')
    ap.add_argument('--slab-ror-min-neighbors', type=int, default=25,
                    help='minimum 3-D neighbours within slab-ror-radius')
    ap.add_argument('--slab-ror-passes', type=int, default=2,
                    help='iterations of the live slab radius-outlier filter')
    ap.add_argument('--slab-min-neighbors', type=int, default=1,
                    help='minimum occupied 8-neighbours per projected slab cell')
    ap.add_argument('--slab-min-component-cells', type=int, default=4,
                    help='minimum 8-connected component size for projected slab cells')
    ap.add_argument('--slab-static-consistency-m', type=float, default=0.90,
                    help='distance to static occupied volume within which weak small slab components are ghost-filtered')
    ap.add_argument('--slab-static-min-component-cells', type=int, default=16,
                    help='minimum component size that may survive inside the static-consistency shell')
    ap.add_argument('--slab-static-fraction-threshold', type=float, default=0.75,
                    help='drop a slab component if at least this fraction of its cells lie inside the static shell')
    ap.add_argument('--slab-require-current', action=argparse.BooleanOptionalAction,
                    default=True,
                    help='confirmed cells must also be occupied in the current slab frame')
    ap.add_argument('--min-depth', type=float, default=1.5)
    ap.add_argument('--max-depth', type=float, default=3.5)
    ap.add_argument('--preferred-depth', type=float, default=2.1)
    ap.add_argument('--max-depth-slope', type=float, default=1.0)
    args = ap.parse_args()
    rclpy.init()
    node = LiveNav2Replanner(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
