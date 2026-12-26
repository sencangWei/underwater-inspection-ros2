# live_opti_acoustic_map_feedback.py — feed canonical map->odom correction to pilot.
"""Convert the canonical ``stage3_map -> stage3_odom`` TF on
``/stage3/live_tf`` into the pilot local_NED frame and override
Pilot.admitted() so control and corridor checks use the unified map pose.

The canonical TF is produced by the unified map TF node (RTAB-Map + Echo
fusion) when Echo pose graph is enabled, or by RTAB-Map directly otherwise.
"""
import json
import math
import os
import time

import numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation

FLIP = np.diag([1., -1., -1.])
MAX_TRANSLATION_M = float(os.environ.get('STAGE3_MAP_FEEDBACK_MAX_TRANSLATION_M', '0.5'))
MAX_ROTATION_RAD = float(os.environ.get('STAGE3_MAP_FEEDBACK_MAX_ROTATION_RAD', '0.10'))


def _mat(q, t):
    M = np.eye(4)
    M[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    M[:3, 3] = [t.x, t.y, t.z]
    return M


def configure(node, *, max_age_s=1.0):
    state = {'T': None, 'wall': 0., 'trace_wall': 0.}
    trace_path = os.environ.get('STAGE3_MAP_FEEDBACK_TRACE')
    trace_file = open(trace_path, 'a', buffering=1) if trace_path else None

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
        if np.linalg.norm(t) > MAX_TRANSLATION_M:
            return sample
        yaw_delta = math.atan2(R[1, 0], R[0, 0])
        if abs(yaw_delta) > MAX_ROTATION_RAD:
            return sample
        pose, vel, tick = sample
        p = R[:2, :2] @ pose[:2] + t[:2]
        out = pose.copy()
        out[0], out[1] = p[0], p[1]
        # Depth stays absolute (pressure-gauge) z; never add the map TF's z.
        out[2] = pose[2]
        out[5] = pose[5] + yaw_delta
        v = R @ np.array([vel[0], vel[1], 0.])
        outv = vel.copy()
        outv[0], outv[1] = v[0], v[1]
        now = time.monotonic()
        if trace_file is not None and now - state['trace_wall'] >= 0.5:
            state['trace_wall'] = now
            trace_file.write(json.dumps({
                'wall': now,
                'tick': int(tick),
                'raw_pose': [float(v) for v in pose[:6]],
                'corrected_pose': [float(v) for v in out[:6]],
                'correction_ned': [float(t[0]), float(t[1]), float(t[2])],
                'yaw_delta_rad': float(yaw_delta),
            }) + '\n')
        return out, outv, tick

    node.admitted = corrected
