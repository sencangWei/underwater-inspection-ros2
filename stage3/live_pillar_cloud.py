"""Append measured RGB points in stage3_odom during a two-lap Stonefish trial."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation

from stereo_rig import cloud_interval_ns
from reconstruct_stereo_surface import (
    CameraInfo, FLIP, Image, INPUT, ODOM_TOPIC, Odometry, STATUS_TOPIC, String,
    admitted_stamp, cloud_xyz, convert_odom, read_stereo_rig, rectified_projection,
    rgb_decode, source_ns, stereo_depth, stereo_matcher,
)


class PillarCloud(Node):
    interval_ns = 1_000_000_000

    def __init__(self, run):
        super().__init__('live_pillar_cloud')
        mounts,self.baseline = read_stereo_rig(run/'config_snapshot/robot.scn')
        self.mount = mounts['left']
        self.path = run/'stereo_cloud'
        self.path.mkdir()
        self.samples = {}
        self.epoch = None
        self.interval_ns = cloud_interval_ns(run)
        self.last = 0
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        for side in ('left','right'):
            for name,cls in (('image_color',Image),('camera_info',CameraInfo)):
                self.create_subscription(cls, f'{INPUT}/{side}/{name}',
                    lambda msg,k=(side,name): self.receive(k,msg), qos_profile_sensor_data)
        self.create_subscription(Odometry, ODOM_TOPIC, lambda m: self.receive('pose',m), qos_profile_sensor_data)
        self.create_subscription(String, STATUS_TOPIC, self.status, qos_profile_sensor_data)

    def status(self, msg):
        row = json.loads(msg.data)
        stamp = admitted_stamp(row)
        if stamp and row.get('clock_map_id'):
            self.receive('epoch',row['clock_map_id'],stamp)

    def receive(self, name, value, stamp=None):
        if stamp is None:
            stamp = source_ns(value.header.stamp)
        if stamp-self.last < self.interval_ns:
            return
        packet = self.samples.setdefault(stamp,{})
        packet[name] = value
        while len(self.samples)>8:
            del self.samples[min(self.samples)]
        if len(packet)!=6 or (self.pending and not self.pending.done()):
            return
        if self.pending:
            self.pending.result()
        if self.epoch is not None and packet['epoch']!=self.epoch:
            raise RuntimeError('refusing to join different odometry epochs')
        self.epoch = packet['epoch']
        self.last = stamp
        self.samples.clear()
        self.pending = self.worker.submit(self.write,stamp,packet)

    def write(self, stamp, packet):
        start = monotonic()
        pose = convert_odom(packet['pose']).pose.pose
        p,q = pose.position,pose.orientation
        body = Rotation.from_quat([q.x,q.y,q.z,q.w])
        center = np.array([p.x,p.y,p.z])+body.apply(FLIP.apply(self.mount.position))
        rotation = body*FLIP*self.mount.rotation
        images = []
        cameras = []
        for side in ('left','right'):
            info = packet[side,'camera_info']
            image = packet[side,'image_color']
            if (image.header.frame_id!=info.header.frame_id or info.header.frame_id!=f'bluerov2/camera_{side}'
                    or (image.width,image.height)!=(info.width,info.height)):
                raise ValueError('camera frame or dimensions disagree')
            proj = rectified_projection(info,side,self.baseline)
            cameras.append((proj[0],proj[5],proj[2],proj[6]))
            images.append(rgb_decode(image))
        if cameras[0]!=cameras[1]:
            raise ValueError('stereo calibration mismatch')
        k = cameras[0]
        fb = k[0]*self.baseline
        depth,_,_ = stereo_depth(*images,fb,stereo_matcher(fb))
        v,u = np.nonzero(depth[::6,::6]>0)
        v,u = v*6,u*6
        xyz = rotation.apply(cloud_xyz(depth[v,u],u,v,k))+center
        # Only publish a filename after the complete ZIP directory is written.
        pending = self.path/'pending.npz'
        extra={}
        if (self.path.parent/'config_snapshot/b0_face_flow').is_file():
            extra=dict(gray=cv2.cvtColor(images[0],cv2.COLOR_RGB2GRAY),intrinsics=k)
        np.savez(pending,**extra,xyz=xyz.astype('f4'),rgb=images[0][v,u],
                 center=center,rotation=rotation.as_quat(),epoch=str(packet['epoch']),
                 body_xyz=[p.x,p.y,p.z],compute_s=monotonic()-start)
        pending.replace(self.path/f'{stamp}.npz')
        return xyz


def main(node_type=PillarCloud):
    cv2.setNumThreads(1)
    rclpy.init()
    node = node_type(Path(sys.argv[1]))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.worker.shutdown()
        if node.pending:
            node.pending.result()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
