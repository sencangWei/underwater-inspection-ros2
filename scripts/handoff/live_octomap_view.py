"""Publish live 3-D occupied voxels for RViz from the stage3 octomap + planning volume.

Subscribes to ``/stage3/map/octomap_full`` (ColorOcTree, non-binary), decodes the
occupied leaves with the project's ``project_octomap_slab`` helper and publishes
``/b0/octomap_voxels`` as a PointCloud2 in ``stage3_map``.  Also publishes the
static occupied voxels of the measured planning volume on
``/b0/planning_volume_voxels`` (local_ned -> stage3_map: x=north, y=-east,
z=-depth).
"""
import argparse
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
from std_msgs.msg import Header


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


class OctomapView(Node):
    def __init__(self, volume_path: Path | None, min_z: float, max_z: float):
        super().__init__('b0_octomap_voxel_view')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.octo_pub = self.create_publisher(PointCloud2, '/b0/octomap_voxels', qos)
        self.vol_pub = self.create_publisher(PointCloud2, '/b0/planning_volume_voxels', qos)
        self._volume_xyz = self._load_volume(volume_path)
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
            return None
        with np.load(path) as d:
            vox = d['voxels']
            origin = d['origin_ned_m']
            step = float(d['resolution_m'])
        idx = np.argwhere(vox == 1)
        if not len(idx):
            return np.empty((0, 3), dtype='<f4')
        ned = origin + (idx + .5) * step
        xyz = np.column_stack((ned[:, 0], -ned[:, 1], -ned[:, 2]))
        return xyz.astype('<f4')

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

    def publish_volume(self):
        if self._volume_xyz is None or not len(self._volume_xyz):
            return
        self.vol_pub.publish(make_cloud('stage3_map', self._volume_xyz, VOLUME_RGB))

    def on_octomap(self, msg):
        now = time.monotonic()
        if now - self.last_proc < 1.5:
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
            xyz = self._drop_isolated(xyz)
            self.octo_pub.publish(make_cloud('stage3_map', xyz, OCTOMAP_RGB))
        except Exception as exc:
            if not self.error_logged:
                self.error_logged = True
                print(f'octomap view error: {type(exc).__name__}: {exc}', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--planning-volume', type=Path, default=DEFAULT_VOLUME)
    ap.add_argument('--min-z', type=float, default=-5.0)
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
