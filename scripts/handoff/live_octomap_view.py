"""Publish live 3-D occupied voxels for RViz from the stage3 octomap + planning volume.

Subscribes to ``/stage3/map/octomap_full`` (ColorOcTree, non-binary), decodes the
occupied leaves with the project's ``project_octomap_slab`` helper and publishes
``/b0/octomap_voxels`` as a PointCloud2 in ``stage3_map``.  Also publishes the
static occupied voxels of the measured planning volume on
``/b0/planning_volume_voxels`` (local_ned -> stage3_map: x=north, y=-east,
z=-depth).

The live navigation slice ``/b0/live_grid_cubes`` is a horizontal slab of that
probabilistic 3-D OctoMap at the robot's current depth (OctoMap already does
hit/miss ray carving and probability clamping).  Cells need several leaves,
8-neighbour support, a connected component and temporal confirmation before
they are drawn, and nothing is accumulated across depths, so empty water stays
empty and the view only shows the layer the planner would actually see.
"""
import argparse
from collections import Counter, deque
import math
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, ColorRGBA
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker


CLOUD_DTYPE = np.dtype({'names': ['x', 'y', 'z', 'rgb'],
                        'formats': ['<f4', '<f4', '<f4', '<u4']})
OCTOMAP_RGB = 0x00FFAA28
VOLUME_RGB = 0x0050C8FF


REPO = Path(__file__).resolve().parents[2]
SLAB_BIN = REPO / '.local' / 'stage3-humble' / 'root' / 'opt' / 'ros' / 'humble' / 'bin' / 'project_octomap_slab'
OCTO_LIB_DIR = REPO / '.local' / 'stage3-humble' / 'root' / 'usr' / 'lib' / 'x86_64-linux-gnu'
DEFAULT_VOLUME = (REPO / 'evidence/phase3/B0_live_opti_echo_omniscan3d_blind_survey_05_measured_volume_01'
                  / 'planning_volume_measured.npz')


def make_cloud(frame, xyz, rgb=0x00FFFFFF):
    xyz = np.asarray(xyz, dtype='<f4').reshape(-1, 3)
    values = np.zeros(len(xyz), dtype=CLOUD_DTYPE)
    values['x'], values['y'], values['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    values['rgb'] = np.uint32(rgb)
    fields = [PointField(name=name, offset=CLOUD_DTYPE.fields[name][1], count=1,
                         datatype=PointField.UINT32 if name == 'rgb' else PointField.FLOAT32)
              for name in CLOUD_DTYPE.names]
    return PointCloud2(header=Header(stamp=Header().stamp, frame_id=frame), height=1,
                       width=len(values), fields=fields, point_step=CLOUD_DTYPE.itemsize,
                       row_step=values.nbytes, data=values.tobytes(), is_dense=True)


def make_marker(frame, xyz, color, scale, alpha=1.0, colors=None):
    """CUBE_LIST occupancy-grid marker (one 3-D cube per occupied cell)."""
    marker = Marker()
    marker.header.frame_id = frame
    marker.header.stamp = Header().stamp
    marker.ns = 'b0_occupancy'
    marker.id = 0
    marker.type = Marker.CUBE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = float(scale)
    marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in xyz]
    if colors is not None:
        marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=float(alpha))
        marker.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(alpha))
                         for c in colors]
    else:
        marker.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(alpha))
    return marker


class OctomapView(Node):
    def __init__(self, volume_path: Path | None, min_z: float, max_z: float):
        super().__init__('b0_octomap_voxel_view')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.octo_pub = self.create_publisher(PointCloud2, '/b0/octomap_voxels', qos)
        self.vol_pub = self.create_publisher(PointCloud2, '/b0/planning_volume_voxels', qos)
        self.octo_marker_pub = self.create_publisher(Marker, '/b0/octomap_markers', 1)
        self.vol_marker_pub = self.create_publisher(Marker, '/b0/planning_volume_markers', 1)
        self.grid_marker_pub = self.create_publisher(Marker, '/b0/live_grid_cubes', 1)
        self.robot_z = -2.5
        self.slice_cells = set()
        self.slice_history = deque(maxlen=4)
        self.slice_res = 0.06
        self.slice_wall = 0.0
        self.slice_half = 0.40
        self.slice_min_leaves = 2
        self.slice_confirm = 2
        self.slice_min_component = 6
        self.create_subscription(Odometry, '/stage3/provisional/odometry',
                                 self.on_provisional_odom, qos_profile_sensor_data)
        self.create_timer(0.8, self.publish_live_grid)
        self._volume_xyz, self._volume_step = self._load_volume(volume_path)
        if self._volume_xyz is not None and len(self._volume_xyz):
            self._volume_xyz = self._drop_isolated(self._volume_xyz, 0.15, 2)
            self._volume_xyz = self._keep_components(self._volume_xyz, 0.15, min_abs=50.0,
                                                     max_abs=50.0, frac=0.0)
            self._volume_xyz = self._sor(self._volume_xyz, k=8, ratio=1.5)
        from octomap_msgs.msg import Octomap
        self.create_subscription(Octomap, '/stage3/map/octomap_full', self.on_octomap,
                                 qos_profile_sensor_data)
        self.create_timer(2.0, self.publish_volume)
        self.min_z, self.max_z = float(min_z), float(max_z)
        self.last_proc = 0.0
        self.error_logged = False

    @staticmethod
    def _load_volume(path: Path | None):
        if path is None or not Path(path).is_file():
            return None, 0.06
        with np.load(path) as d:
            vox = d['voxels']
            origin = d['origin_ned_m']
            step = float(d['resolution_m'])
        idx = np.argwhere(vox == 1)
        if not len(idx):
            return np.empty((0, 3), dtype='<f4'), step
        ned = origin + (idx + .5) * step
        xyz = np.column_stack((ned[:, 0], -ned[:, 1], -ned[:, 2]))
        return xyz.astype('<f4'), step

    @staticmethod
    def _drop_isolated(xyz, radius=0.20, min_neighbors=2):
        """Drop stray single voxels that have fewer than min_neighbors within radius."""
        if len(xyz) < 3:
            return xyz
        try:
            from scipy.spatial import cKDTree
            nb = cKDTree(xyz).query_ball_point(xyz, radius, return_length=True)
            return xyz[nb >= min_neighbors]
        except Exception:
            return xyz

    @staticmethod
    def _sor(xyz, k=8, ratio=1.2):
        """PCL-style Statistical Outlier Removal (kNN mean distance)."""
        if len(xyz) <= k:
            return xyz
        try:
            from scipy.spatial import cKDTree
            d, _ = cKDTree(xyz).query(xyz, k=k + 1)
            mean = d[:, 1:].mean(axis=1)
            return xyz[mean <= mean.mean() + ratio * mean.std()]
        except Exception:
            return xyz

    @staticmethod
    def _keep_components(xyz, radius=0.16, min_abs=40.0, max_abs=250.0, frac=0.05):
        """Drop floating noise blobs: keep connected components whose size is
        at least max(min_abs, min(max_abs, frac * largest_component))."""
        if len(xyz) < 3:
            return xyz
        try:
            from scipy.spatial import cKDTree
            from scipy.sparse import coo_matrix
            from scipy.sparse.csgraph import connected_components
            pairs = cKDTree(xyz).query_pairs(radius, output_type='ndarray')
            n = len(xyz)
            if len(pairs) == 0:
                return xyz[:0]
            g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
            _, labels = connected_components(g, directed=False)
            sizes = np.bincount(labels)
            threshold = max(min_abs, min(max_abs, frac * int(sizes.max())))
            return xyz[sizes[labels] >= threshold]
        except Exception:
            return xyz

    def on_provisional_odom(self, msg):
        z = float(msg.pose.pose.position.z)
        if math.isfinite(z):
            self.robot_z = z

    def _connected_cells(self, cells):
        """Keep 8-connected components of at least slice_min_component cells."""
        remaining = set(cells)
        kept = set()
        while remaining:
            seed = remaining.pop()
            comp = [seed]
            stack = [seed]
            while stack:
                cx, cy = stack.pop()
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        nb = (cx + dx, cy + dy)
                        if nb in remaining:
                            remaining.remove(nb)
                            comp.append(nb)
                            stack.append(nb)
            if len(comp) >= self.slice_min_component:
                kept.update(comp)
        return kept

    def update_live_slice(self, xyz, res):
        """Robot-depth horizontal slab of the 3-D OctoMap, temporally confirmed.

        Cells are world-grid cells (so they are comparable across frames), need
        slice_min_leaves octomap leaves, an 8-neighbour, a connected component
        and slice_confirm votes in the recent slice history.  Nothing accumulates
        across depths, so the slice never turns into a filled water column.
        """
        slab = xyz[np.abs(xyz[:, 2] - self.robot_z) <= self.slice_half] if len(xyz) else xyz
        cand = set()
        if len(slab) >= self.slice_min_leaves:
            keys = np.floor(slab[:, :2] / res).astype(np.int64)
            uniq, counts = np.unique(keys, axis=0, return_counts=True)
            dense = {(int(a), int(b)) for (a, b), c in zip(uniq, counts)
                     if c >= self.slice_min_leaves}
            supported = {k for k in dense
                         if any((k[0] + dx, k[1] + dy) in dense
                                for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                                if dx or dy)}
            cand = self._connected_cells(supported)
        self.slice_history.append(cand)
        votes = Counter()
        for frame in self.slice_history:
            votes.update(frame)
        self.slice_cells = {key for key in cand if votes[key] >= self.slice_confirm}
        self.slice_res = res
        self.slice_wall = time.monotonic()

    def publish_live_grid(self):
        if not self.slice_cells or time.monotonic() - self.slice_wall > 4.0:
            return
        res = self.slice_res
        keys = np.asarray(list(self.slice_cells), dtype=float)
        xyz = np.column_stack(((keys[:, 0] + .5) * res, (keys[:, 1] + .5) * res,
                               np.full(len(keys), self.robot_z)))
        # Colour by robot depth (same blue->cyan->green->yellow->red ramp as the
        # height-coloured cubes), so a dive visibly changes the slice colour.
        v = float(np.clip((self.robot_z + 4.5) / 3.5, 0.0, 1.0))
        c = (max(0.12, 2.0 * v - 1.0), 1.0 - abs(v - 0.5), min(1.0, 2.0 - 2.0 * v))
        marker = Marker()
        marker.header.frame_id = 'stage3_map'
        marker.header.stamp = Header().stamp
        marker.ns = 'b0_live_grid'
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        s = res * 0.94
        marker.scale.x = marker.scale.y = marker.scale.z = s
        marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.9)
        marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in xyz]
        marker.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=0.9)
                         for _ in range(len(xyz))]
        self.grid_marker_pub.publish(marker)

    def publish_volume(self):
        if self._volume_xyz is None or not len(self._volume_xyz):
            return
        self.vol_pub.publish(make_cloud('stage3_map', self._volume_xyz, VOLUME_RGB))
        # Semi-transparent, slightly inset cubes so the sensor point clouds
        # stay visible together with the occupancy grid.
        self.vol_marker_pub.publish(make_marker(
            'stage3_map', self._volume_xyz, (80 / 255., 200 / 255., 1.0),
            self._volume_step * 0.72, alpha=0.22))

    def on_octomap(self, msg):
        now = time.monotonic()
        if now - self.last_proc < 0.5:
            return
        if (msg.header.frame_id != 'stage3_map' or msg.id != 'ColorOcTree' or msg.binary
                or not len(msg.data) or not math.isfinite(msg.resolution) or msg.resolution <= 0.):
            return
        self.last_proc = now
        try:
            with tempfile.NamedTemporaryFile(prefix='octo-view-', suffix='.bin', delete=False) as f:
                f.write(msg.data.tobytes())
                name = f.name
            env = {'LD_LIBRARY_PATH': f'{OCTO_LIB_DIR}:/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu'}
            proc = subprocess.run([str(SLAB_BIN), str(float(msg.resolution)), name,
                                   str(self.min_z), str(self.max_z)],
                                  capture_output=True, text=True, timeout=4.0, env=env)
            Path(name).unlink(missing_ok=True)
            if proc.returncode != 0:
                raise RuntimeError(proc.stderr.strip()[:200])
            rows = [tuple(map(float, line.split())) for line in proc.stdout.splitlines() if line.strip()]
            xyz = np.asarray([(r[0], r[1], r[2]) for r in rows], dtype='<f4').reshape(-1, 3)
            xyz = self._drop_isolated(xyz, 0.25, 5)
            xyz = self._keep_components(xyz, 0.16)
            xyz = self._sor(xyz, k=8, ratio=1.2)
            self.update_live_slice(xyz, float(msg.resolution))
            self.octo_pub.publish(make_cloud('stage3_map', xyz, OCTOMAP_RGB))
            leaf = sorted(r[3] for r in rows if len(r) > 3 and r[3] > 0)
            scale = leaf[len(leaf) // 2] * 0.94 if leaf else float(msg.resolution) * 0.94
            # Height-coloured cubes (blue -> cyan -> green -> yellow -> red),
            # same convention as the first-version demo occupied grid.
            v = np.clip((xyz[:, 2] + 4.5) / 3.5, 0.0, 1.0)
            cube_rgb = np.column_stack((np.maximum(0.12, 2.0 * v - 1.0),
                                        1.0 - np.abs(v - 0.5),
                                        np.minimum(1.0, 2.0 - 2.0 * v)))
            self.octo_marker_pub.publish(make_marker(
                'stage3_map', xyz, (1.0, 1.0, 1.0), max(0.03, scale * 0.8),
                alpha=0.9, colors=cube_rgb))
        except Exception as exc:
            if not self.error_logged:
                self.error_logged = True
                print(f'octomap view error: {type(exc).__name__}: {exc}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--planning-volume', type=Path, default=DEFAULT_VOLUME)
    ap.add_argument('--min-z', type=float, default=-7.0)
    ap.add_argument('--max-z', type=float, default=0.0)
    args = ap.parse_args()
    rclpy.init()
    node = OctomapView(args.planning_volume, args.min_z, args.max_z)
    node.publish_volume()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
