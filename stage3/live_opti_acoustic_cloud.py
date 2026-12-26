"""Online Stonefish FLS endpoint mapping with admitted SVIn2 and native RTAB-Map."""
import argparse
from bisect import bisect_left
from collections import Counter, OrderedDict
from functools import partial
import json
from math import isfinite
from pathlib import Path
import sys
import time
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as Stamp
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header, String, ColorRGBA
from geometry_msgs.msg import Point
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

if __package__:
    from .local_mapping_odom import BODY, FLIP, ODOM, source_ns
else:
    from local_mapping_odom import BODY, FLIP, ODOM, source_ns

_ROOT = Path(__file__).resolve().parents[1]
for _path in (_ROOT / 'src', _ROOT):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import sonar_hardware
from b0.mapping.sonar_cloud import (
    decode_fls as _decode_fls_core,
    downsample_into,
    fan_directions as _fan_directions,
    fls_peaks as _fls_peaks_core,
    pose_at as _pose_at_core,
    pose_values,
    scan_body_points,
    scan_matches_spec,
)


FLS = 'bluerov2/optical_acoustic_fls'
RAW_FLS = f'/{FLS}/image'
ADMITTED_ODOM = '/stage3/provisional/odometry'
OPTICAL = '/stage3/map/cloud_map'
MAP = 'stage3_map'
ACOUSTIC_MAP = '/stage3/opti_acoustic/acoustic_map'
FUSED_MAP = '/stage3/opti_acoustic/cloud_map'
OMNISCAN_MAP = '/stage3/omniscan3d/cloud_map'
STATUS = '/stage3/opti_acoustic/status'
BEAMS, BINS, FAN = 128, 256, 90.
MIN_RANGE, MAX_RANGE, MIN_PEAK = .3, 6., 18
MAX_GAP_NS = 220_000_000
VOXEL_M = .06
ACOUSTIC_COLOR = 0xf0a22a
OPTICAL_COLOR = 0x68bde5
OMNISCAN_COLOR = 0x5fe0b4
POINT_DTYPE = np.dtype({'names': ['x', 'y', 'z', 'rgb', 'source'],
                        'formats': ['<f4', '<f4', '<f4', '<u4', 'u1'],
                        'offsets': [0, 4, 8, 12, 16], 'itemsize': 20})


def sonar_mount(scene):
    sonar = ET.parse(scene).find(".//sensor[@name='optical_acoustic_fls'][@type='fls']")
    if sonar is None or sonar.find("link[@name='base_link']") is None:
        raise ValueError('expected the native FLS attached to base_link')
    specs, settings, origin = (sonar.find(k) for k in ('specs', 'settings', 'origin'))
    if specs is None or settings is None or origin is None:
        raise ValueError('unexpected native FLS calibration')
    shape = tuple(float(specs.attrib[k]) for k in ('beams', 'bins', 'horizontal_fov', 'vertical_fov'))
    ranges = tuple(float(settings.attrib[k]) for k in ('range_min', 'range_max'))
    if not any(shape == (spec.beams, spec.bins, spec.horizontal_fov, spec.vertical_fov)
               and ranges == (spec.range_min, spec.range_max)
               for profile in sonar_hardware.PROFILES
               for spec in sonar_hardware.layout_for(profile).sensors):
        raise ValueError('unexpected native FLS calibration')
    xyz, angles = (np.fromstring(origin.attrib[k], sep=' ') for k in ('xyz', 'rpy'))
    if any(v.shape != (3,) or not np.isfinite(v).all() for v in (xyz, angles)):
        raise ValueError('invalid native FLS extrinsics')
    return FLIP.apply(xyz), FLIP * Rotation.from_euler('xyz', angles)


def fan_directions(beams=BEAMS, fan=FAN):
    return _fan_directions(beams, fan)


DIRECTIONS = fan_directions()
_LEGACY_SPEC = sonar_hardware.layout_for('legacy').fls


def fls_peaks(msg, spec=None, directions=None):
    spec = _LEGACY_SPEC if spec is None else spec
    if directions is None and spec is _LEGACY_SPEC:
        directions = DIRECTIONS
    return _fls_peaks_core(msg, spec, directions)


def decode_fls(msg, spec=None, directions=None):
    spec = _LEGACY_SPEC if spec is None else spec
    if directions is None and spec is _LEGACY_SPEC:
        directions = DIRECTIONS
    return _decode_fls_core(msg, spec, directions, min_peak=MIN_PEAK)


def pose_at(poses, tick):
    return _pose_at_core(poses, tick, max_gap_ns=MAX_GAP_NS)


def build_cloud(frame, tick, xyz, colors, labels):
    fields = [PointField(name=name, offset=POINT_DTYPE.fields[name][1], count=1,
                         datatype=PointField.UINT8 if name == 'source' else PointField.FLOAT32)
              for name in POINT_DTYPE.names]
    values = np.zeros(len(xyz), dtype=POINT_DTYPE)
    for i, name in enumerate(('x', 'y', 'z')):
        values[name] = xyz[:, i]
    values['rgb'], values['source'] = colors, labels
    stamp = Stamp(sec=tick // 1_000_000_000, nanosec=tick % 1_000_000_000)
    return PointCloud2(header=Header(stamp=stamp, frame_id=frame), height=1, width=len(values), fields=fields,
                       point_step=POINT_DTYPE.itemsize, row_step=values.nbytes, data=values.tobytes(), is_dense=True)


def component_keep(xyz, radius=0.25, min_abs=30.0, max_abs=200.0, frac=0.01):
    """Drop floating noise blobs: keep connected components at least
    max(min_abs, min(max_abs, frac * largest_component)) points."""
    n = len(xyz)
    if n < 3:
        return np.ones(n, dtype=bool)
    try:
        from scipy.spatial import cKDTree
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        pairs = cKDTree(xyz).query_pairs(radius, output_type='ndarray')
        if len(pairs) == 0:
            return np.zeros(n, dtype=bool)
        g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
        _, labels = connected_components(g, directed=False)
        sizes = np.bincount(labels)
        threshold = max(min_abs, min(max_abs, frac * int(sizes.max())))
        return sizes[labels] >= threshold
    except Exception:
        return np.ones(n, dtype=bool)


def sor_keep(xyz, k=8, ratio=1.0):
    """PCL-style Statistical Outlier Removal: keep points whose mean distance
    to their k nearest neighbours is within mean + ratio * std."""
    if len(xyz) <= k:
        return np.ones(len(xyz), dtype=bool)
    try:
        from scipy.spatial import cKDTree
        d, _ = cKDTree(xyz).query(xyz, k=k + 1)
        mean = d[:, 1:].mean(axis=1)
        return mean <= mean.mean() + ratio * mean.std()
    except Exception:
        return np.ones(len(xyz), dtype=bool)


def voxel_downsample(xyz, rgb=None, voxel=0.10):
    """Sparse display downsample: one representative point per 10 cm voxel."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    if not len(xyz):
        return xyz, (np.zeros((0,), dtype='<u4') if rgb is not None else None)
    keys = np.floor(xyz / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    idx.sort()
    return xyz[idx], (rgb[idx] if rgb is not None else None)


def build_occupancy_marker(optical_xyz, acoustic_xyz, frame, voxel=0.10):
    """Clean live occupancy grid: every filtered optical voxel (already sparse
    10 cm lattice) plus Echo voxels with >=2 point support."""
    key_sets = []
    if optical_xyz is not None and len(optical_xyz):
        ok = np.floor(np.asarray(optical_xyz, dtype=np.float32).reshape(-1, 3) / voxel).astype(np.int64)
        key_sets.append(np.unique(ok, axis=0))
    if acoustic_xyz is not None and len(acoustic_xyz):
        ak = np.floor(np.asarray(acoustic_xyz, dtype=np.float32).reshape(-1, 3) / voxel).astype(np.int64)
        uniq_a, counts = np.unique(ak, axis=0, return_counts=True)
        if (counts >= 2).any():
            key_sets.append(uniq_a[counts >= 2])
    if not key_sets:
        return None
    uniq = np.unique(np.vstack(key_sets), axis=0)
    centers = (uniq + 0.5) * voxel
    v = np.clip((centers[:, 2] + 4.5) / 3.5, 0.0, 1.0)
    rgb = np.column_stack((np.maximum(0.12, 2.0 * v - 1.0),
                           1.0 - np.abs(v - 0.5),
                           np.minimum(1.0, 2.0 - 2.0 * v)))
    marker = Marker()
    marker.header.frame_id = frame
    marker.header.stamp = Header().stamp
    marker.ns = 'b0_live_occ'
    marker.id = 0
    marker.type = Marker.CUBE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = voxel * 0.82
    marker.color = ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.9)
    marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in centers]
    marker.colors = [ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=0.9) for c in rgb]
    return marker


def optical_points(cloud):
    if cloud.header.frame_id != MAP or source_ns(cloud.header.stamp) <= 0:
        raise ValueError('expected native RTAB-Map cloud in stage3_map')
    fields = {field.name: field.datatype for field in cloud.fields}
    color_field = next((name for name in ('rgb', 'rgba') if fields.get(name) in
                        (PointField.UINT32, PointField.FLOAT32)), None)
    names = ('x', 'y', 'z') + ((color_field,) if color_field else ())
    raw = read_points(cloud, field_names=names)
    xyz = np.column_stack([raw[name] for name in ('x', 'y', 'z')])
    good = np.isfinite(xyz).all(axis=1)
    colors = (raw[color_field].view(np.uint32)[good] & 0xffffff if color_field
              else np.full(good.sum(), OPTICAL_COLOR, dtype=np.uint32))
    return xyz[good], colors


class LiveCloud(Node):
    def __init__(self, scene, voxel_m=VOXEL_M, echo_scan_topic=None, scan_topics=False):
        super().__init__('stage3_live_opti_acoustic')
        self.echo_scan_topic = echo_scan_topic
        self.scan_topics = bool(scan_topics)
        self.echo_source = 'scan' if (echo_scan_topic or self.scan_topics) else 'image'
        if not isfinite(voxel_m) or voxel_m<=0:
            raise ValueError('voxel size must be positive and finite')
        self.voxel_m=voxel_m
        self.layout=sonar_hardware.read_layout(scene)
        self.fls=self.layout.fls
        self.directions=fan_directions(self.fls.beams,self.fls.horizontal_fov)
        self.sonar_p, self.sonar_r = sonar_hardware.mount(self.fls)
        self.omni_specs=self.layout.omniscan
        self.omni_dirs=[fan_directions(s.beams,s.horizontal_fov) for s in self.omni_specs]
        self.omni_mounts=[sonar_hardware.mount(s) for s in self.omni_specs]
        self.poses, self.pending = OrderedDict(), OrderedDict()
        self.omni_pending=[OrderedDict() for _ in self.omni_specs]
        self.omni_input_ns=[0 for _ in self.omni_specs]
        self.omni_source_ns=[0 for _ in self.omni_specs]
        self.voxels, self.omni_voxels, self.counts = {}, {}, Counter()
        self.voxel_hits, self.omni_hits = Counter(), Counter()
        self.input_fls_ns = self.fls_source_ns = self.optical_ns = 0
        self.optical = self.fls_pose_bracket = None
        self.last_acoustic = self.last_fused = self.last_omni = None
        if echo_scan_topic or self.scan_topics:
            from b0_msgs.msg import SonarScan as RosSonarScan

            fls_scan_topic = echo_scan_topic or self.fls.scan_topic
            if not fls_scan_topic:
                raise ValueError('layout forward FLS has no scan_topic')
            self.create_subscription(
                RosSonarScan, fls_scan_topic, self.echo_scan, 10)
        else:
            self.create_subscription(Image, self.fls.topic, self.image, qos_profile_sensor_data)
        for index, spec in enumerate(self.omni_specs):
            if self.scan_topics:
                from b0_msgs.msg import SonarScan as RosSonarScan

                if not spec.scan_topic:
                    raise ValueError(f'{spec.name}: layout sensor has no scan_topic')
                self.create_subscription(
                    RosSonarScan, spec.scan_topic, partial(self.omni_scan, index), 10)
            else:
                self.create_subscription(Image, spec.topic, partial(self.omni_image, index),
                                         qos_profile_sensor_data)
        self.create_subscription(Odometry, ADMITTED_ODOM, self.odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, OPTICAL, self.on_optical, qos_profile_sensor_data)
        self.tf = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf, self)
        self.map_tf = OrderedDict()
        self.pending_since = {}
        self.create_subscription(TFMessage, '/tf', self.on_map_tf, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.acoustic_pub = self.create_publisher(PointCloud2, ACOUSTIC_MAP, qos)
        self.omni_pub = self.create_publisher(PointCloud2, OMNISCAN_MAP, qos)
        self.fused_pub = self.create_publisher(PointCloud2, FUSED_MAP, qos)
        self.occ_pub = self.create_publisher(Marker, '/b0/live_occupied_markers', qos)
        self.status_pub = self.create_publisher(String, STATUS, qos)
        self.create_timer(.7, self.publish_maps)
        self.get_logger().info('Using original FLS stamps, admitted SVIn2 poses and private native RTAB-Map')

    def odom(self, msg):
        tick = source_ns(msg.header.stamp)
        if (msg.header.frame_id, msg.child_frame_id) != (ODOM, BODY) or tick <= next(reversed(self.poses), 0):
            self.counts['odom_rejected'] += 1
            return
        try:
            self.poses[tick] = pose_values(msg.pose.pose.position, msg.pose.pose.orientation)
        except ValueError:
            self.counts['odom_rejected'] += 1
            return
        if len(self.poses) > 64:
            self.poses.popitem(last=False)
        self.counts['odom_admitted'] += 1
        self.integrate()
        for index in range(len(self.omni_specs)):
            self.integrate_omni(index)

    def image(self, msg):
        self.counts['fls_received'] += 1
        tick = source_ns(msg.header.stamp)
        try:
            points = decode_fls(msg, self.fls, self.directions)
            if tick <= self.input_fls_ns:
                raise ValueError('repeated or out-of-order FLS source stamp')
        except ValueError:
            self.counts['fls_rejected'] += 1
            return
        self.input_fls_ns = tick
        if not len(points):
            self.counts['fls_no_return'] += 1
            return
        self.pending[tick] = self.sonar_p + self.sonar_r.apply(points)
        if len(self.pending) > 64:
            self.pending.popitem(last=False)
            self.counts['fls_without_pose'] += 1
        self.integrate()

    def echo_scan(self, msg):
        self.counts['fls_received'] += 1
        try:
            from b0.adapters.ros2.scan_codec import from_ros_message

            scan = from_ros_message(msg)
        except Exception:
            self.counts['fls_rejected'] += 1
            return
        if not scan_matches_spec(scan, self.fls):
            self.counts['fls_profile_rejected'] += 1
            return
        tick = int(scan.stamp_ns)
        if tick <= self.input_fls_ns:
            self.counts['fls_rejected'] += 1
            return
        self.input_fls_ns = tick
        if not scan.valid_mask.any():
            self.counts['fls_no_return'] += 1
            return
        self.pending[tick] = self.sonar_p + scan_body_points(scan)
        if len(self.pending) > 64:
            self.pending.popitem(last=False)
            self.counts['fls_without_pose'] += 1
        self.integrate()

    def omni_image(self, index, msg):
        spec = self.omni_specs[index]
        self.counts[f'omni_{spec.name}_received'] += 1
        tick = source_ns(msg.header.stamp)
        try:
            points = decode_fls(msg, spec, self.omni_dirs[index])
            if tick <= self.omni_input_ns[index]:
                raise ValueError('repeated or out-of-order Omniscan3D source stamp')
        except ValueError:
            self.counts[f'omni_{spec.name}_rejected'] += 1
            return
        self.omni_input_ns[index] = tick
        if not len(points):
            self.counts[f'omni_{spec.name}_no_return'] += 1
            return
        p, r = self.omni_mounts[index]
        self.omni_pending[index][tick] = p + r.apply(points)
        if len(self.omni_pending[index]) > 64:
            self.omni_pending[index].popitem(last=False)
            self.counts[f'omni_{spec.name}_without_pose'] += 1
        self.integrate_omni(index)

    def omni_scan(self, index, msg):
        spec = self.omni_specs[index]
        self.counts[f'omni_{spec.name}_received'] += 1
        try:
            from b0.adapters.ros2.scan_codec import from_ros_message

            scan = from_ros_message(msg)
        except Exception:
            self.counts[f'omni_{spec.name}_rejected'] += 1
            return
        if not scan_matches_spec(scan, spec):
            self.counts[f'omni_{spec.name}_profile_rejected'] += 1
            return
        tick = int(scan.stamp_ns)
        if tick <= self.omni_input_ns[index]:
            self.counts[f'omni_{spec.name}_rejected'] += 1
            return
        self.omni_input_ns[index] = tick
        if not scan.valid_mask.any():
            self.counts[f'omni_{spec.name}_no_return'] += 1
            return
        p, _ = self.omni_mounts[index]
        self.omni_pending[index][tick] = p + scan_body_points(scan)
        if len(self.omni_pending[index]) > 64:
            self.omni_pending[index].popitem(last=False)
            self.counts[f'omni_{spec.name}_without_pose'] += 1
        self.integrate_omni(index)

    def on_map_tf(self, msg):
        """Cache stage3_map->stage3_odom corrections so each sonar scan can be
        integrated with the map correction contemporaneous with its timestamp."""
        added = False
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) != (MAP, ODOM):
                continue
            tick = source_ns(tf.header.stamp)
            if tick <= 0:
                continue
            try:
                self.map_tf[tick] = pose_values(tf.transform.translation, tf.transform.rotation)
            except ValueError:
                continue
            added = True
            while len(self.map_tf) > 1024:
                self.map_tf.popitem(last=False)
        if added:
            self.integrate()
            for index in range(len(self.omni_specs)):
                self.integrate_omni(index)

    def _map_tf_for_tick(self, tick):
        hist = self.map_tf
        if not hist:
            return 'wait'
        times = list(hist)
        i = bisect_left(times, tick)
        if i < len(times) and times[i] == tick:
            return hist[tick]
        if i == 0:
            return hist[times[0]]
        if i == len(times):
            since = self.pending_since.setdefault(tick, time.monotonic())
            if time.monotonic() - since < 1.5:
                return 'wait'
            return hist[times[-1]]
        res = _pose_at_core(hist, tick, max_gap_ns=2_000_000_000)
        return (res[0], res[1]) if res is not None else hist[times[i - 1]]

    def integrate(self):
        latest = next(reversed(self.poses), 0)
        for tick in list(self.pending):
            if tick > latest:
                break  # Wait for a source-time bracket, never predict a pose.
            result = pose_at(self.poses, tick)
            if result is None:
                self.pending.pop(tick, None)
                ps = getattr(self, 'pending_since', None)
                if ps is not None:
                    ps.pop(tick, None)
                self.counts['fls_without_pose'] += 1
                continue
            lookup = getattr(self, '_map_tf_for_tick', None)
            maptf = lookup(tick) if lookup else None
            if maptf == 'wait':
                break
            points = self.pending.pop(tick)
            ps = getattr(self, 'pending_since', None)
            if ps is not None:
                ps.pop(tick, None)
            p, r, self.fls_pose_bracket = result
            world = p + r.apply(points)  # stage3_odom frame
            if maptf is not None:
                tp, tr = maptf
                world = tp + tr.apply(world)  # stage3_map frame at scan time
                self.counts['fls_map_pose'] += 1
            else:
                self.counts['fls_odom_fallback'] += 1
            hits = getattr(self, 'voxel_hits', None)
            if hits is None:
                hits = Counter()
                self.voxel_hits = hits
            for key, pt in zip(np.floor(world / self.voxel_m).astype(np.int64), world):
                k = tuple(key)
                self.voxels.setdefault(k, pt)
                hits[k] += 1
            self.fls_source_ns = tick
            self.counts['fls_integrated'] += 1
            self.counts['fls_endpoints'] += len(points)

    def integrate_omni(self, index):
        spec = self.omni_specs[index]
        latest = next(reversed(self.poses), 0)
        for tick in list(self.omni_pending[index]):
            if tick > latest:
                break
            result = pose_at(self.poses, tick)
            if result is None:
                self.omni_pending[index].pop(tick, None)
                ps = getattr(self, 'pending_since', None)
                if ps is not None:
                    ps.pop(tick, None)
                self.counts[f'omni_{spec.name}_without_pose'] += 1
                continue
            lookup = getattr(self, '_map_tf_for_tick', None)
            maptf = lookup(tick) if lookup else None
            if maptf == 'wait':
                break
            points = self.omni_pending[index].pop(tick)
            ps = getattr(self, 'pending_since', None)
            if ps is not None:
                ps.pop(tick, None)
            p, r, _ = result
            world = p + r.apply(points)  # stage3_odom frame
            if maptf is not None:
                tp, tr = maptf
                world = tp + tr.apply(world)  # stage3_map frame at scan time
                self.counts[f'omni_{spec.name}_map_pose'] += 1
            else:
                self.counts[f'omni_{spec.name}_odom_fallback'] += 1
            hits = getattr(self, 'omni_hits', None)
            if hits is None:
                hits = Counter()
                self.omni_hits = hits
            for key, pt in zip(np.floor(world / self.voxel_m).astype(np.int64), world):
                k = tuple(key)
                self.omni_voxels.setdefault(k, pt)
                hits[k] += 1
            self.omni_source_ns[index] = tick
            self.counts[f'omni_{spec.name}_integrated'] += 1
            self.counts[f'omni_{spec.name}_endpoints'] += len(points)

    def _robot_map_pose(self):
        poses = getattr(self, 'poses', None)
        hist = getattr(self, 'map_tf', None)
        if not poses or not hist:
            return None
        try:
            p, _ = next(reversed(poses.items()))[1]
            tp, tr = hist[max(hist)]
            return tp + tr.apply(p)
        except Exception:
            return None

    def on_optical(self, cloud):
        tick = source_ns(cloud.header.stamp)
        if tick < self.optical_ns:
            return
        try:
            data = optical_points(cloud)
        except (ValueError, AssertionError):
            self.counts['optical_rejected'] += 1
            return
        if len(data[0]):
            xyz, rgb = data
            # Keep only the local optical neighbourhood (<=4 m from robot):
            # distant accumulated stereo noise is what makes the cloud look
            # like a floating blob instead of the nearby pillar shape.
            robot = self._robot_map_pose() if hasattr(self, '_robot_map_pose') else None
            if robot is not None and len(xyz):
                near = np.linalg.norm(xyz - robot, axis=1) <= 4.0
                xyz, rgb = xyz[near], rgb[near]
            # Drop isolated optical points (stereo match outliers / particle
            # hits) before they reach the fused cloud shown in RViz.
            if len(xyz) >= 3:
                try:
                    from scipy.spatial import cKDTree
                    keep = cKDTree(xyz).query_ball_point(xyz, 0.30, return_length=True) >= 4
                    keep = keep & sor_keep(xyz, k=8, ratio=0.9)
                    keep = keep & component_keep(xyz, radius=0.25, min_abs=40.0,
                                                 max_abs=300.0, frac=0.01)
                    xyz, rgb = voxel_downsample(xyz[keep], rgb[keep], 0.10)
                except Exception:
                    pass
            self.optical, self.optical_ns = (xyz, rgb), tick
            self.counts['optical_frames'] += 1

    def publish_maps(self):
        # Drop single-frame voxels (sonar speckle / particle hits); require the
        # same voxel to be hit in at least two frames before publishing.
        def collected(voxels, hits):
            # Require >=3 frame hits and at least one 6-neighbour cell with >=2
            # hits: drops transient particle/speckle voxels while keeping surfaces.
            out = []
            for k, pt in voxels.items():
                if hits[k] < 3:
                    continue
                for dx, dy, dz in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                    nb = (k[0] + dx, k[1] + dy, k[2] + dz)
                    if nb in voxels and hits[nb] >= 2:
                        out.append(pt)
                        break
            return np.asarray(out, dtype='<f4').reshape(-1, 3)

        acoustic_xyz = collected(self.voxels, self.voxel_hits)
        omni_xyz = collected(self.omni_voxels, self.omni_hits)
        if len(acoustic_xyz):
            acoustic_xyz = acoustic_xyz[sor_keep(acoustic_xyz, k=8, ratio=1.5)]
            acoustic_xyz = acoustic_xyz[component_keep(acoustic_xyz, radius=0.25)]
        if len(omni_xyz):
            omni_xyz = omni_xyz[sor_keep(omni_xyz, k=8, ratio=1.5)]
            omni_xyz = omni_xyz[component_keep(omni_xyz, radius=0.25)]
        n = len(acoustic_xyz)
        omni_n = len(omni_xyz)
        omni_tick = max(self.omni_source_ns, default=0)
        optical_count = len(self.optical[0]) if self.optical is not None else 0
        fused_count = 0
        map_transform_ns = max(self.map_tf) if getattr(self, 'map_tf', None) else 0
        # Sonar voxels are already in stage3_map (per-scan map->odom correction
        # stored at integration time), so every cloud is published in MAP.
        acoustic_key = (self.fls_source_ns, n)
        if n and acoustic_key != self.last_acoustic:
            self.acoustic_pub.publish(build_cloud(MAP, self.fls_source_ns, acoustic_xyz,
                                                  ACOUSTIC_COLOR, 2))
            self.last_acoustic = acoustic_key
        omni_key = (omni_tick, omni_n)
        if omni_n and omni_key != self.last_omni:
            self.omni_pub.publish(build_cloud(MAP, omni_tick, omni_xyz,
                                              OMNISCAN_COLOR, 3))
            self.last_omni = omni_key
        if (n or omni_n) and optical_count:
            signature = (acoustic_key, omni_key, self.optical_ns)
            if signature != self.last_fused:
                optical_xyz, optical_rgb = self.optical
                xyz = np.vstack((optical_xyz, acoustic_xyz, omni_xyz))
                rgb = np.r_[optical_rgb, np.full(n, ACOUSTIC_COLOR, dtype=np.uint32),
                            np.full(omni_n, OMNISCAN_COLOR, dtype=np.uint32)]
                labels = np.repeat((1, 2, 3), (optical_count, n, omni_n))
                stamp_ns = max(self.optical_ns, self.fls_source_ns, omni_tick)
                self.fused_pub.publish(build_cloud(MAP, stamp_ns, xyz, rgb, labels))
                self.last_fused = signature
                self.counts['fused_published'] += 1
            fused_count = n + omni_n + optical_count
        occ_pub = getattr(self, 'occ_pub', None)
        if occ_pub is not None:
            marker = build_occupancy_marker(
                self.optical[0] if optical_count else None,
                acoustic_xyz if n else None, MAP, voxel=0.10)
            if marker is not None:
                occ_pub.publish(marker)
        status = dict(counts=dict(self.counts), optical_points=optical_count, acoustic_points=n,
                      omniscan_points=omni_n, acoustic_voxel_m=self.voxel_m,
                      fused_points=fused_count, optical_source_ns=self.optical_ns, fls_source_ns=self.fls_source_ns,
                      omniscan_source_ns=omni_tick, fls_pose_bracket_ns=self.fls_pose_bracket,
                      map_transform_ns=map_transform_ns, sonar_profile=self.layout.profile,
                      echo_source=self.echo_source, echo_scan_topic=self.echo_scan_topic)
        self.status_pub.publish(String(data=json.dumps(status, sort_keys=True)))


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--scene', type=Path, required=True)
    args.add_argument('--acoustic-voxel-m',type=float,default=VOXEL_M)
    args.add_argument('--echo-scan-topic', default=None,
                      help='subscribe to canonical b0_msgs/SonarScan instead of raw Echo Image')
    args.add_argument('--scan-topics', action='store_true',
                      help='subscribe every layout sensor to its YAML SonarScan topic')
    opts, ros_args = args.parse_known_args()
    rclpy.init(args=ros_args)
    node = LiveCloud(opts.scene, opts.acoustic_voxel_m,
                     echo_scan_topic=opts.echo_scan_topic, scan_topics=opts.scan_topics)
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
