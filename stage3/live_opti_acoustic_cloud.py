"""Online Stonefish FLS endpoint mapping with admitted SVIn2 and native RTAB-Map."""
import argparse
from bisect import bisect_left
from collections import Counter, OrderedDict
from functools import partial
import json
from math import isfinite
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import rclpy
from builtin_interfaces.msg import Time as Stamp
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import Image, PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

if __package__:
    from .local_mapping_odom import BODY, FLIP, ODOM, source_ns
else:
    from local_mapping_odom import BODY, FLIP, ODOM, source_ns

_ROOT = Path(__file__).resolve().parents[1]
for _path in (_ROOT / 'src', _ROOT):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import sonar_hardware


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


def scan_matches_spec(scan, spec):
    """True when a received SonarScan describes the scene sensor ``spec``."""
    profile = scan.profile
    if profile is None or profile.sensor_id != spec.sensor_id:
        return False
    if scan.frame_id != profile.frame_id:
        return False
    if (profile.beams, profile.bins) != (spec.beams, spec.bins):
        return False
    for got, want in (
            (profile.horizontal_fov_rad, np.deg2rad(spec.horizontal_fov)),
            (profile.vertical_fov_rad, np.deg2rad(spec.vertical_fov)),
            (profile.range_min_m, spec.range_min),
            (profile.range_max_m, spec.range_max)):
        if got is None or not np.isclose(float(got), float(want), atol=1e-6):
            return False
    mount_xyz, mount_rpy = sonar_hardware.mount(spec)
    if not np.allclose(np.asarray(profile.mount_xyz_m, dtype=float), mount_xyz, atol=1e-5):
        return False
    return np.allclose(Rotation.from_euler('xyz', profile.mount_rpy_rad).as_matrix(),
                       mount_rpy.as_matrix(), atol=1e-5)


def scan_body_points(scan):
    """Body-FLU points (relative to the sensor phase centre) from a SonarScan."""
    valid = scan.valid_mask
    az = scan.azimuth_rad[valid]
    el = scan.elevation_rad[valid]
    rng = scan.ranges_m[valid]
    directions = np.column_stack((
        np.cos(el) * np.cos(az),
        np.cos(el) * np.sin(az),
        np.sin(el),
    ))
    return directions * rng[:, None]


def fan_directions(beams=BEAMS, fan=FAN):
    # Native Stonefish partitions the fan into <=20° pinhole subviews,
    # using the widest view's projection for all of them.
    views = int(np.ceil(fan / 20.))
    width = int(np.floor(beams / views + .5))
    widths = [width] * (views - 1) + [beams - width * (views - 1)]
    wide = max(widths)
    half = np.deg2rad(fan * wide / beams / 2.)
    edge = -np.deg2rad(fan / 2.)
    angles = []
    for n in widths:
        angles.extend(edge + half + np.arctan(((np.arange(n) + .5) * 2. / wide - 1.) * np.tan(half)))
        edge += np.deg2rad(fan * n / beams)
    a = np.asarray(angles)
    return np.column_stack((np.sin(a), np.zeros(beams), np.cos(a)))


DIRECTIONS = fan_directions()
_LEGACY_SPEC = sonar_hardware.layout_for('legacy').fls


def fls_peaks(msg, spec=None, directions=None):
    spec = _LEGACY_SPEC if spec is None else spec
    if directions is None:
        directions = DIRECTIONS if spec is _LEGACY_SPEC else fan_directions(spec.beams, spec.horizontal_fov)
    if (msg.header.frame_id != spec.frame or source_ns(msg.header.stamp) <= 0
            or msg.encoding not in ('mono8', '8UC1') or (msg.width, msg.height) != (spec.beams, spec.bins)
            or msg.step < spec.beams or len(msg.data) != spec.bins * msg.step):
        raise ValueError('invalid original-stamp FLS header or layout')
    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(spec.bins, msg.step)[:, :spec.beams]
    peak = image.argmax(axis=0)
    ranges = spec.range_min + (spec.bins - 1 - peak + .5) * (spec.range_max - spec.range_min) / spec.bins
    return directions * ranges[:, None], image[peak, np.arange(spec.beams)]


def decode_fls(msg, spec=None, directions=None):
    points, strength = fls_peaks(msg, spec, directions)
    return points[strength >= MIN_PEAK]


def pose_values(translation, orientation):
    p = np.array((translation.x, translation.y, translation.z))
    q = np.array((orientation.x, orientation.y, orientation.z, orientation.w))
    if not np.isfinite(p).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.) > .001:
        raise ValueError('invalid pose')
    return p, Rotation.from_quat(q)


def pose_at(poses, tick):
    """Exact or bounded two-sided association. Never extrapolate."""
    times = list(poses)
    i = bisect_left(times, tick)
    if i < len(times) and times[i] == tick:
        return *poses[tick], (tick, tick)
    if i == 0 or i == len(times) or times[i] - times[i-1] > MAX_GAP_NS:
        return None
    lo, hi = times[i-1], times[i]
    p, r = poses[lo]
    p2, r2 = poses[hi]
    f = (tick - lo) / (hi - lo)
    rotation = Slerp([0., 1.], Rotation.from_quat([r.as_quat(), r2.as_quat()]))(f)
    return (1. - f) * p + f * p2, rotation, (lo, hi)


def downsample_into(voxels, xyz, voxel_m=VOXEL_M):
    for key, p in zip(np.floor(xyz / voxel_m).astype(np.int64), xyz):
        # Retain an actual measured endpoint, not a voxel center or surface fill.
        voxels.setdefault(tuple(key), p)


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
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.acoustic_pub = self.create_publisher(PointCloud2, ACOUSTIC_MAP, qos)
        self.omni_pub = self.create_publisher(PointCloud2, OMNISCAN_MAP, qos)
        self.fused_pub = self.create_publisher(PointCloud2, FUSED_MAP, qos)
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

    def integrate(self):
        latest = next(reversed(self.poses), 0)
        for tick in list(self.pending):
            if tick > latest:
                break  # Wait for a source-time bracket, never predict a pose.
            points = self.pending.pop(tick)
            result = pose_at(self.poses, tick)
            if result is None:
                self.counts['fls_without_pose'] += 1
                continue
            p, r, self.fls_pose_bracket = result
            downsample_into(self.voxels, p + r.apply(points), self.voxel_m)
            self.fls_source_ns = tick
            self.counts['fls_integrated'] += 1
            self.counts['fls_endpoints'] += len(points)

    def integrate_omni(self, index):
        spec = self.omni_specs[index]
        latest = next(reversed(self.poses), 0)
        for tick in list(self.omni_pending[index]):
            if tick > latest:
                break
            points = self.omni_pending[index].pop(tick)
            result = pose_at(self.poses, tick)
            if result is None:
                self.counts[f'omni_{spec.name}_without_pose'] += 1
                continue
            p, r, _ = result
            downsample_into(self.omni_voxels, p + r.apply(points), self.voxel_m)
            self.omni_source_ns[index] = tick
            self.counts[f'omni_{spec.name}_integrated'] += 1
            self.counts[f'omni_{spec.name}_endpoints'] += len(points)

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
            self.optical, self.optical_ns = data, tick
            self.counts['optical_frames'] += 1

    def publish_maps(self):
        n = len(self.voxels)
        omni_n = len(self.omni_voxels)
        omni_tick = max(self.omni_source_ns, default=0)
        optical_count = len(self.optical[0]) if self.optical is not None else 0
        fused_count = map_transform_ns = 0
        # Delay coordinate array construction until we have new inputs.
        acoustic_key = (self.fls_source_ns, n)
        if n and acoustic_key != self.last_acoustic:
            self.acoustic_pub.publish(build_cloud(ODOM, self.fls_source_ns, np.asarray(list(self.voxels.values())),
                                                  ACOUSTIC_COLOR, 2))
            self.last_acoustic = acoustic_key
        omni_key = (omni_tick, omni_n)
        if omni_n and omni_key != self.last_omni:
            self.omni_pub.publish(build_cloud(ODOM, omni_tick, np.asarray(list(self.omni_voxels.values())),
                                              OMNISCAN_COLOR, 3))
            self.last_omni = omni_key
        if (n or omni_n) and optical_count:
            try:
                tf = self.tf.lookup_transform(MAP, ODOM, Time())
            except TransformException:
                self.counts['missing_map_transform'] += 1
            else:
                t, r = pose_values(tf.transform.translation, tf.transform.rotation)
                map_transform_ns = source_ns(tf.header.stamp)
                signature = (acoustic_key, omni_key, self.optical_ns, map_transform_ns)
                if signature != self.last_fused:
                    optical_xyz, optical_rgb = self.optical
                    sonar_xyz = t + r.apply(np.asarray(list(self.voxels.values()))) if n else np.empty((0, 3))
                    omni_xyz = t + r.apply(np.asarray(list(self.omni_voxels.values()))) if omni_n else np.empty((0, 3))
                    xyz = np.vstack((optical_xyz, sonar_xyz, omni_xyz))
                    rgb = np.r_[optical_rgb, np.full(n, ACOUSTIC_COLOR, dtype=np.uint32),
                                np.full(omni_n, OMNISCAN_COLOR, dtype=np.uint32)]
                    labels = np.repeat((1, 2, 3), (optical_count, n, omni_n))
                    stamp_ns = max(self.optical_ns, self.fls_source_ns, omni_tick)
                    self.fused_pub.publish(build_cloud(MAP, stamp_ns, xyz, rgb, labels))
                    self.last_fused = signature
                    self.counts['fused_published'] += 1
                fused_count = n + omni_n + optical_count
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
