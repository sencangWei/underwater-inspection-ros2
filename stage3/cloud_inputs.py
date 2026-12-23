"""Independent B0 PointCloud2 inputs. Does not accept truth or command topics."""

import argparse
from collections import Counter, OrderedDict
import json
from time import monotonic_ns
from xml.etree import ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from message_filters import Subscriber, TimeSynchronizer
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, FluidPressure, Image, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from local_mapping_odom import BODY, FLIP, MappingPressure, admitted_stamp, convert_odom, source_ns
from sonar_cloud import BEAM_FRAME, beam_to_cloud, sonar_mount
from stereo_rig import read_stereo_rig, rectified_projection


STEREO = '/bluerov2/stereo'
OUT_STEREO = '/stage3/stereo'
MSIS = '/bluerov2/msis/last_beam'


def transform(parent, child, translation, rotation):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    t, q = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = map(float, translation)
    q.x, q.y, q.z, q.w = rotation.as_quat()
    return msg


class Inputs(Node):
    def __init__(self, scene, with_odom, *, odom_only=False, pressure_depth=False,
                 stereo_median_kernel=0):
        super().__init__('stage3_cloud_inputs')
        self.counts = Counter()
        self.stereo_median_kernel = int(stereo_median_kernel)
        self.mapping_pressure = MappingPressure() if pressure_depth else None
        if pressure_depth:
            pressure_mount = ET.parse(scene).find('.//sensor[@name="pressure"][@type="pressure"]')
            if (pressure_mount is None or pressure_mount.find("link[@name='base_link']") is None
                    or pressure_mount.find('origin') is None
                    or tuple(map(float, pressure_mount.find('origin').get('xyz', '').split())) != (0., 0., 0.)):
                raise ValueError('the experimental gauge depth requires a body-centered pressure sensor')
            self.create_subscription(Clock, '/clock', self.pressure_clock, qos_profile_sensor_data)
            self.create_subscription(FluidPressure, '/stage2/feedback/depth', self.pressure, qos_profile_sensor_data)
        if odom_only:
            self.setup_odom(publish_tf=False)
            self.get_logger().info('Original-stamp admitted odometry only; no stereo or PointCloud2 output')
            return
        self.mounts, self.baseline = read_stereo_rig(scene)
        self.static = StaticTransformBroadcaster(self)
        self.stereo_out = {}
        source = []
        extrinsics = []
        for side, mount in self.mounts.items():
            for cls, input_name, output_name in ((Image, 'image_color', 'image_rect'),
                                                 (CameraInfo, 'camera_info', 'camera_info')):
                source.append(Subscriber(self, cls, f'{STEREO}/{side}/{input_name}', qos_profile=qos_profile_sensor_data))
                self.stereo_out[side, cls] = self.create_publisher(cls, f'{OUT_STEREO}/{side}/{output_name}', 8)
            # The optical image is already rectified. PointCloudNode consumes it separately.
            extrinsics.append(transform(BODY, f'bluerov2/camera_{side}', FLIP.apply(mount.position), FLIP * mount.rotation))
        self.sync = TimeSynchronizer(source, queue_size=8)
        self.sync.registerCallback(self.stereo)
        if ET.parse(scene).find(".//sensor[@name='msis'][@type='msis']") is not None:
            p, r = sonar_mount(scene)
            extrinsics.append(transform(BODY, BEAM_FRAME, FLIP.apply(p), FLIP * Rotation.from_matrix(r)))
            self.static.sendTransform(extrinsics)
            self.sonar_out = self.create_publisher(PointCloud2, '/stage3/sonar/points', 16)
            self.create_subscription(LaserScan, MSIS, self.beam, qos_profile_sensor_data)
        else:
            self.static.sendTransform(extrinsics)
        if with_odom:
            self.setup_odom(publish_tf=True)
        self.get_logger().info(f'Original-stamp inputs, scene baseline={self.baseline:.9f} m, provisional_odom={with_odom}')

    def pressure_clock(self, msg):
        self.mapping_pressure.observe_clock(source_ns(msg.clock), monotonic_ns())

    def pressure(self, msg):
        self.mapping_pressure.observe(msg, monotonic_ns())

    def setup_odom(self, *, publish_tf):
        self.dynamic = TransformBroadcaster(self) if publish_tf else None
        self.odom_out = self.create_publisher(Odometry, '/stage3/provisional/odometry', 16)
        self.odometry, self.admissions = OrderedDict(), OrderedDict()
        self.last_odom, self.epoch = 0, None
        self.epoch_changed = False
        self.create_subscription(Odometry, '/stage2/feedback/odometry', self.odom, qos_profile_sensor_data)
        self.create_subscription(String, '/stage2/feedback/status', self.status, qos_profile_sensor_data)

    def stereo(self, left, left_info, right, right_info):
        pairs = (('left', left, left_info), ('right', right, right_info))
        try:
            if any(source_ns(msg.header.stamp) <= 0 or img.header.frame_id != f'bluerov2/camera_{side}' or
                   img.header.frame_id != msg.header.frame_id or (img.width, img.height) != (msg.width, msg.height)
                   for side, img, msg in pairs):
                raise ValueError('invalid camera header or dimensions')
            if (left_info.width, left_info.height, list(left_info.k)) != (right_info.width, right_info.height, list(right_info.k)):
                raise ValueError('simulation stereo eyes have different intrinsics')
            for side, _, info in pairs:
                info.p = rectified_projection(info, side, self.baseline)
        except ValueError as exc:
            self.counts['stereo_rejected'] += 1
            if self.counts['stereo_rejected'] == 1:
                self.get_logger().error(str(exc))
            return
        for side, image, info in pairs:
            self.stereo_out[side, CameraInfo].publish(info)
            self.stereo_out[side, Image].publish(self._filter_stereo(image))
        self.counts['stereo_exact_pairs'] += 1

    def _filter_stereo(self, msg):
        if self.stereo_median_kernel <= 1:
            return msg
        import cv2
        channels = {'bgr8': 3, 'rgb8': 3, 'mono8': 1}.get(msg.encoding)
        if channels is None:
            return msg
        width, height = int(msg.width), int(msg.height)
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        rows = raw.reshape(height, int(msg.step))[:, :width * channels]
        if channels == 1:
            image = rows.reshape(height, width)
        else:
            image = rows.reshape(height, width, channels)
        k = self.stereo_median_kernel | 1
        filtered = cv2.medianBlur(np.ascontiguousarray(image), k)
        out = type(msg)()
        out.header = msg.header
        out.height, out.width = height, width
        out.encoding = msg.encoding
        out.is_bigendian = msg.is_bigendian
        out.step = width * channels
        out.data = bytes(filtered.tobytes())
        self.counts['stereo_filtered'] += 1
        return out

    def beam(self, scan):
        point, status = beam_to_cloud(scan)
        self.counts[f'msis_{status}'] += 1
        if point is not None:
            self.sonar_out.publish(point)

    def odom(self, msg):
        key = source_ns(msg.header.stamp)
        self.odometry[key] = msg
        if len(self.odometry) > 64:
            self.odometry.popitem(last=False)
        self.publish_odom(key)

    def status(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        key = admitted_stamp(status)
        if key is None or not status.get('clock_map_id'):
            return
        if self.epoch is not None and status['clock_map_id'] != self.epoch:
            if not self.epoch_changed:
                self.get_logger().error('Stage 2 epoch changed. Restart isolated mapping output.')
                self.epoch_changed = True
            return
        self.epoch = status['clock_map_id']
        self.admissions[key] = True
        if len(self.admissions) > 64:
            self.admissions.popitem(last=False)
        self.publish_odom(key)

    def publish_odom(self, key):
        if self.epoch_changed or key <= self.last_odom or key not in self.admissions or key not in self.odometry:
            return
        self.admissions.pop(key)
        try:
            original = self.odometry.pop(key)
            depth = None
            if self.mapping_pressure is not None:
                depth = self.mapping_pressure.at(key, monotonic_ns())
                if depth is None:
                    self.counts['pressure_missing_or_expired'] += 1
                    return
            msg = convert_odom(original, gauge_depth=depth)
        except ValueError:
            self.counts['odom_rejected'] += 1
            return
        self.odom_out.publish(msg)
        if self.dynamic is not None:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            tf = transform(msg.header.frame_id, msg.child_frame_id, (p.x, p.y, p.z), Rotation.from_quat((q.x, q.y, q.z, q.w)))
            tf.header.stamp = msg.header.stamp
            self.dynamic.sendTransform(tf)
        self.last_odom = key
        self.counts['odom_admitted'] += 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--scene', type=Path, required=True)
    outputs = ap.add_mutually_exclusive_group()
    outputs.add_argument('--provisional-odom', action='store_true')
    outputs.add_argument('--odom-only', action='store_true', help='record admitted poses without constructing any point cloud')
    ap.add_argument('--pressure-depth', action='store_true',
                    help='use independent Stonefish B0 gauge depth for admitted mapping poses')
    ap.add_argument('--stereo-median-kernel', type=int, default=0,
                    help='median filter kernel applied only to RTAB stereo images (0/1=off)')
    args, ros_args = ap.parse_known_args()
    if args.pressure_depth and not (args.odom_only or args.provisional_odom):
        ap.error('--pressure-depth requires a mapping odometry output')
    rclpy.init(args=ros_args)
    node = Inputs(args.scene, args.provisional_odom, odom_only=args.odom_only,
                  pressure_depth=args.pressure_depth,
                  stereo_median_kernel=args.stereo_median_kernel)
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
