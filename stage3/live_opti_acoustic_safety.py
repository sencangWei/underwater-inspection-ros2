# live_opti_acoustic_safety.py — reactive FLS proximity guard for live runs.
"""Hook pilot.position.compute_control and back off when the native FLS sees
an obstacle closer than a safe threshold. Read-only with respect to map/state.
"""
import math
import os
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

BEAMS = int(os.environ.get('STAGE3_FLS_BEAMS', 128))
BINS = int(os.environ.get('STAGE3_FLS_BINS', 256))
MIN_RANGE = float(os.environ.get('STAGE3_FLS_MIN_RANGE', .3))
MAX_RANGE = float(os.environ.get('STAGE3_FLS_MAX_RANGE', 6.))
MIN_PEAK = int(os.environ.get('STAGE3_FLS_MIN_PEAK', 18))
TOPIC = '/bluerov2/optical_acoustic_fls/image'


def _min_range(msg):
    if msg.encoding not in ('mono8', '8UC1') or (msg.width, msg.height) != (BEAMS, BINS):
        return None
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.step < BEAMS or arr.size < BINS * msg.step:
        return None
    img = arr[:BINS * msg.step].reshape(BINS, msg.step)[:, :BEAMS]
    peak = img.argmax(axis=0)
    strength = img[peak, np.arange(BEAMS)]
    valid = strength >= MIN_PEAK
    if not valid.any():
        return None
    ranges = MIN_RANGE + (BINS - 1 - peak + .5) * (MAX_RANGE - MIN_RANGE) / BINS
    return float(ranges[valid].min())


def configure(node, *, trigger_m=None, clear_m=None):
    import os
    if trigger_m is None:
        trigger_m = float(os.environ.get('STAGE3_FLS_SAFETY_TRIGGER_M', '.46'))
    if clear_m is None:
        clear_m = float(os.environ.get('STAGE3_FLS_SAFETY_CLEAR_M', '.60'))
    state = {'range': None, 'wall': 0., 'active': False, 'last_report': 0.}
    node.fls_safety_active = False
    node.fls_safety_range = None

    def on_image(msg):
        r = _min_range(msg)
        if r is not None:
            state.update(range=r, wall=time.monotonic())

    node.create_subscription(Image, TOPIC, on_image, qos_profile_sensor_data)
    original = node.position.compute_control

    def controlled(target, pose, velocity, dt):
        now = time.monotonic()
        fresh = state['wall'] > 0. and now - state['wall'] <= 0.6
        r = state['range'] if fresh else None
        if r is not None:
            if state['active']:
                if r >= clear_m:
                    state['active'] = False
            elif r <= trigger_m:
                state['active'] = True
        t = target.copy()
        backoff = 0.
        if state['active'] and r is not None:
            yaw = float(pose[5])
            fwd = np.array([math.cos(yaw), math.sin(yaw)])
            backoff = min(.30, max(.05, clear_m - r + .05))
            t[:2] = t[:2] - backoff * fwd
            t[3] = yaw
        if now - state['last_report'] >= .5 and (state['active'] or r is not None and r <= trigger_m + .04):
            if hasattr(node, 'report'):
                node.report('fls_safety', min_range_m=None if r is None else round(r, 3),
                            active=state['active'], backoff_m=round(backoff, 3))
            state['last_report'] = now
        node.fls_safety_active = bool(state['active'] and r is not None)
        node.fls_safety_range = r
        return original(t, pose, velocity, dt)

    node.position.compute_control = controlled
