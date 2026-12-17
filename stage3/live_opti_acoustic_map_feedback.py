# live_opti_acoustic_map_feedback.py — feed RTAB-Map map->odom correction back to pilot pose.
"""Convert RTAB-Map's map->odom TF correction into the pilot local_NED frame and
override Pilot.admitted() so control and corridor checks use the corrected pose.
"""
import math
import time

import numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation

FLIP = np.diag([1., -1., -1.])


def _mat(q, t):
    M = np.eye(4)
    M[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def configure(node, *, max_age_s=1.0):
    state = {'T': None, 'wall': 0.}

    def on_tf(msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ('stage3_map', 'stage3_odom'):
                state['T'] = _mat(tf.transform.rotation, tf.transform.translation)
                state['wall'] = time.monotonic()

    node.create_subscription(TFMessage, '/stage3/live_tf', on_tf, qos_profile_sensor_data)
    original = node.admitted
    node.raw_admitted = original

    def corrected():
        sample = original()
        if sample is None or state['T'] is None or time.monotonic() - state['wall'] > max_age_s:
            return sample
        T = state['T']
        R = FLIP @ T[:3, :3] @ FLIP
        t = FLIP @ T[:3, 3]
        # Reject implausibly large corrections to avoid a bad TF destabilizing control.
        if np.linalg.norm(t) > 1.0:
            return sample
        pose, vel, tick = sample
        p = R[:2, :2] @ pose[:2] + t[:2]
        yaw = pose[5] + math.atan2(R[1, 0], R[0, 0])
        out = pose.copy()
        out[0], out[1] = p[0], p[1]
        out[2] = pose[2] + t[2]
        out[5] = yaw
        v = R @ np.array([vel[0], vel[1], 0.])
        outv = vel.copy()
        outv[0], outv[1] = v[0], v[1]
        return out, outv, tick

    node.admitted = corrected
