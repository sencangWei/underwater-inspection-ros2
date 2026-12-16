"""Private, provisional Z-up/FLU projection of admitted Stage 2 odometry."""

from collections import deque
from copy import deepcopy
from math import isfinite
import os

import numpy as np
from scipy.spatial.transform import Rotation


ODOM = 'stage3_odom'
BODY = 'stage3_base_link'
# This is a local x-forward/left/up gauge, not georeferenced ENU.
FLIP = Rotation.from_matrix(np.diag((1., -1., -1.)))
_COV_SIGNS = np.tile((1., -1., -1.), 2)


def source_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def admitted_stamp(status):
    selected = 'fusion' if os.environ.get('STAGE3_B1_FIDUCIAL_AID') == '1' else 'svin2'
    if (status.get('feedback_source') == selected and status.get('truth_comparison') is False and
            status.get('time_status') == 'valid' and status.get('full_state_valid') is True and
            status.get('odometry_published') is True and type(status.get('source_ns')) is int and
            status['source_ns'] > 0):
        return status['source_ns']
    return None


class MappingPressure:
    """Gauge pressure delivered by Stage 2, paired causally at the mapping pose boundary."""

    def __init__(self):
        self.samples = deque(maxlen=64)
        self.clock = None

    def observe_clock(self, stamp, receipt):
        if self.clock is not None and stamp < self.clock[0]:
            self.samples.clear()
        self.clock = (stamp, receipt)

    def observe(self, msg, receipt):
        tick = source_ns(msg.header.stamp)
        if (msg.header.frame_id != 'bluerov2/pressure' or tick <= 0 or
                not isfinite(msg.fluid_pressure) or msg.fluid_pressure <= 0 or
                not isfinite(msg.variance) or msg.variance < 0):
            return
        scale = 1031. * 9.81
        self.samples.append((tick, receipt, msg.fluid_pressure / scale, msg.variance / scale**2))

    def at(self, pose_ns, now):
        if self.clock is None or pose_ns > self.clock[0] or not 0 <= now-self.clock[1] <= 600_000_000:
            return None
        candidates = (row for row in self.samples if
                      0 <= pose_ns-row[0] <= 250_000_000 and
                      0 <= self.clock[0]-row[0] <= 250_000_000 and
                      0 <= now-row[1] <= 600_000_000)
        return max(candidates, default=None)


def convert_odom(msg, *, gauge_depth=None):
    if (msg.header.frame_id, msg.child_frame_id) != ('local_ned', 'bluerov2/base_link') or source_ns(msg.header.stamp) <= 0:
        raise ValueError('expected admitted Stage 2 local-NED / FRD odometry')
    result = deepcopy(msg)
    result.header.frame_id, result.child_frame_id = ODOM, BODY
    pose, twist = result.pose.pose, result.twist.twist
    q = pose.orientation
    quat = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(quat).all() or abs(np.linalg.norm(quat) - 1.) > 1e-3:
        raise ValueError('non-unit Stage 2 orientation')
    q.x, q.y, q.z, q.w = (FLIP * Rotation.from_quat(quat) * FLIP.inv()).as_quat()
    for vector in (pose.position, twist.linear, twist.angular):
        if not np.isfinite((vector.x, vector.y, vector.z)).all():
            raise ValueError('nonfinite Stage 2 odometry')
        vector.y, vector.z = -vector.y, -vector.z
    for field in (result.pose, result.twist):
        cov = np.asarray(field.covariance).reshape(6, 6)
        if not np.isfinite(cov).all():
            raise ValueError('nonfinite Stage 2 covariance')
        field.covariance = (cov * np.outer(_COV_SIGNS, _COV_SIGNS)).ravel().tolist()
    if gauge_depth is not None:
        _, _, depth_m, variance_m2 = gauge_depth
        pose.position.z = -depth_m
        # Preserve the native uncertainty floor. The hybrid Z has no modeled
        # cross-covariances with native XY or attitude.
        cov = np.array(result.pose.covariance).reshape(6, 6)
        variance = max(cov[2, 2], variance_m2)
        cov[2, :] = cov[:, 2] = 0.
        cov[2, 2] = variance
        result.pose.covariance = cov.ravel().tolist()
    return result
