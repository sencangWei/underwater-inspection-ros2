"""Opt-in B0 control estimate. Never publish prediction as localization feedback."""
from collections import deque
from time import monotonic

import numpy as np
from scipy.spatial.transform import Rotation

from b1_fiducial_aid import Observation, InertialSeed, propagate_imu
from local_mapping_odom import source_ns

FRESH_NS = 250_000_000
MAX_ANCHOR_NS = 350_000_000


class ControlPrediction:
    def __init__(self, *, yaw_scan=False):
        self.yaw_scan = yaw_scan
        self.rejection = None
        # Cover the 350 ms prediction limit plus seed bracket at up to 200 Hz.
        self.samples = deque(maxlen=96)
        self.seed = self.epoch = None

    def ingest(self, msg):
        tick = source_ns(msg.header.stamp)
        a, w = msg.linear_acceleration, msg.angular_velocity
        accel = np.array([a.x,a.y,a.z])
        gyro = np.array([w.x,w.y,w.z])
        if (tick <= 0 or msg.header.frame_id != 'bluerov2/imu'
                or not np.isfinite([accel,gyro]).all()
                or (self.samples and tick <= self.samples[-1][0])):
            self.samples.clear()
            self.seed = None
            return
        self.samples.append((tick,accel,gyro))

    def predict(self, now, raw, status, odom):
        self.rejection = 'invalid_anchor'
        epoch = status.get('clock_map_id')
        if not epoch or epoch != self.epoch:
            self.seed = None
            self.epoch = epoch
        if not epoch or status.get('feedback_source') != 'svin2':
            self.seed = None
            return None
        if raw is not None:
            pose, velocity, stamp = raw
            if (status.get('full_state_valid') is not True or status.get('source_ns') != stamp
                    or now < stamp
                    or (self.seed and stamp < self.seed.stamp)):
                self.seed = None
                return None
            if self.seed is None or self.seed.stamp != stamp:
                # Status and clock are independent callbacks. A delayed status
                # can only continue an already accepted anchor, never seed one.
                if now-stamp > FRESH_NS:
                    self.seed = None
                    return None
                cov = np.asarray(odom.pose.covariance).reshape(6,6)
                twist = np.asarray(odom.twist.covariance).reshape(6,6)
                if any(not np.isfinite(c).all() or np.any(c.diagonal()<0) for c in (cov,twist)):
                    self.seed = None
                    return None
                anchor = Observation(pose[:3].copy(),Rotation.from_euler('xyz',pose[3:]),cov,0.,())
                self.seed = InertialSeed(stamp,anchor,velocity[:3].copy(),twist)
        elif (not self.seed or status.get('reason') != 'stale_source_stamp'
              or status.get('source_ns') != self.seed.stamp or not status.get('depth_valid')):
            self.seed = None
            return None
        if not 0 < now-self.seed.stamp <= MAX_ANCHOR_NS:
            return None
        try:
            obs,(v,w,_) = propagate_imu(self.seed,now,list(self.samples))
        except ValueError as exc:
            self.rejection = str(exc)
            return None
        self.rejection = None
        # Keep the original stamp for status lookup and the two-frame recovery gate.
        if self.yaw_scan:
            # Negligible translation on this route. Do not integrate accelerometer
            # noise into the horizontal position or velocity used for damping.
            return (np.r_[self.seed.pose.position,obs.rotation.as_euler('xyz')],
                    np.r_[self.seed.velocity_body,w], self.seed.stamp)
        return np.r_[obs.position,obs.rotation.as_euler('xyz')],np.r_[v,w],self.seed.stamp


def configure_prediction(node, *, yaw_scan=False):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    model = ControlPrediction(yaw_scan=yaw_scan)
    node.create_subscription(Imu,'/bluerov2/imu',model.ingest,qos_profile_sensor_data)
    original = node.admitted
    last, result = None, None

    def admitted():
        nonlocal last, result
        if node.started is None or node.finished is not None or node.loss or not node.health:
            model.seed = None
            return original()
        if node.tick == last:
            return result
        last = node.tick
        raw = original()
        fresh = raw if raw is not None and 0 <= last-raw[2] <= FRESH_NS else None
        status = next(reversed(node.health.values()))
        if (not node.pressure or not 0 <= last-node.pressure[0] <= 250_000_000
                or monotonic()-node.pressure[2] > .5):
            model.seed = None
            result = fresh
            return result
        # The status callback can arrive one control tick before its odometry.
        # Only continue a previously admitted pair, using its own health row.
        # predict() still checks freshness, stale-only bridging and IMU coverage.
        pending = None
        stamp = status.get('source_ns')
        if (model.seed is not None and stamp not in node.odom
                and isinstance(stamp, int) and model.seed.stamp < stamp <= last
                and last-stamp <= FRESH_NS and status.get('feedback_source') == 'svin2'
                and status.get('clock_map_id') == model.epoch
                and status.get('reason') == 'selected_source_admitted'
                and all(status.get(k) is True for k in ('horizontal_valid','full_state_valid','depth_valid'))
                and (raw is None or raw[2] == model.seed.stamp)):
            previous = node.health.get(model.seed.stamp)
            if (previous and previous.get('source_ns') == model.seed.stamp
                    and previous.get('clock_map_id') == model.epoch):
                pending = stamp
                status = previous
        predicted = model.predict(last,raw,status,node.odom[raw[2]] if raw else None)
        result = predicted if predicted is not None else fresh
        if result is None:
            node.report('prediction_rejected', reason=model.rejection,
                        status=status.get('reason'),imu_age_ns=last-model.samples[-1][0] if model.samples else None)
        if predicted is not None:
            pose, _, stamp = predicted
            node.report('control_prediction',anchor_ns=stamp,bridge=fresh is None,pending_odom_ns=pending,
                        xy=pose[:2].tolist(),yaw=float(pose[5]))
        return result

    node.admitted = admitted
