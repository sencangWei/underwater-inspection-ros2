"""Fail-closed, source-stamped state selection for isolated Stage 2 simulation.

The selected estimator's six-dimensional pose/twist are not replaced by an
independent pressure channel. Controllers use the latter for vertical control.
No internal estimator state, truth, pressure, or uncertainty is silently made
available in place of a failed input.
"""

from collections import OrderedDict, deque
from dataclasses import dataclass
from math import atan2, isfinite

import numpy as np
from scipy.spatial.transform import Rotation

from local_ned_feedback import (BODY_FRAME, LOCAL_FRAME, GaugePressure,
                                LocalNedFeedback, WorldOdom)
from time_contract import TimeContract
from covariance_calibration import (calibrate_pose_covariance,
                                    calibrate_horizontal_covariance)


FEEDBACK_ODOM = '/stage2/feedback/odometry'
FEEDBACK_STATUS = '/stage2/feedback/status'
DEPTH_PRESSURE = '/stage2/feedback/depth'
SVIN2_PRESSURE = '/stage2/feedback/svin2_pressure'
MODES = ('truth', 'svin2', 'fusion')
SOURCE_ODOM = {'truth':'/bluerov2/odometry', 'svin2':'/stage2_vio/okvis_odometry',
               'fusion':'/stage2_ekf3/odometry'}
SOURCE_STATUS = {'svin2':'/stage2_vio/output_status', 'fusion':'/stage2_ekf3/output_status'}
SOURCE_PRESSURE = '/bluerov2/pressure'
PRESSURE_FRAME = 'bluerov2/pressure'
TRUTH_CHILD = 'bluerov2/odometry'  # Stonefish sensor reports its name, twist is FRD.

ODOM_MAX_AGE_NS = 250_000_000
PRESSURE_MAX_AGE_NS = 250_000_000   # Nominal 10 Hz + one missing sample and half period.
CLOCK_WALL_MAX_NS = 600_000_000
SAMPLE_WALL_MAX_NS = 600_000_000
FUTURE_SLOP_NS = 150_000_000
HISTORY_LIMIT = 64
HORIZONTAL_AXES = (0,1,5)  # x, y, projected heading / body yaw rate


@dataclass(frozen=True)
class RawOdom:
    stamp_ns: int
    frame_id: str
    child_frame_id: str
    position: tuple
    quaternion: tuple
    linear_velocity: tuple
    angular_velocity: tuple
    pose_covariance: tuple
    twist_covariance: tuple


@dataclass(frozen=True)
class RawPressure:
    stamp_ns: int
    frame_id: str
    pressure_pa: float
    variance_pa2: float


@dataclass(frozen=True)
class Sample:
    raw: object
    wall_receipt_ns: int


@dataclass(frozen=True)
class Snapshot:
    status: dict
    odometry: RawOdom | None


def covariance(data):
    """Accept only informative covariance, never the default all-zero arrays."""
    a = np.asarray(data,dtype=float)
    if a.shape!=(36,) or not np.isfinite(a).all():
        raise ValueError('covariance_missing_or_invalid')
    return _positive_covariance(a.reshape(6,6))


def _positive_covariance(a):
    if not np.all(a.diagonal()>0) or not np.allclose(a,a.T,rtol=1e-8,atol=1e-10):
        raise ValueError('covariance_missing_or_invalid')
    if np.linalg.eigvalsh(a)[0] < -1e-10:
        raise ValueError('covariance_missing_or_invalid')
    return a


def horizontal_covariance(data):
    """Deserialize explicitly unsupported axes as null, not fake zeros."""
    if not isinstance(data,(list,tuple)) or len(data)!=36:
        raise ValueError('invalid_horizontal_covariance_schema')
    axis_indices = {i*6+j for i in HORIZONTAL_AXES for j in HORIZONTAL_AXES}
    if any((type(x) not in (int,float) or not isfinite(x)) if i in axis_indices else x is not None
           for i,x in enumerate(data)):
        raise ValueError('invalid_horizontal_covariance_schema')
    selected = np.array([[data[i*6+j] for j in HORIZONTAL_AXES] for i in HORIZONTAL_AXES])
    return _positive_covariance(selected)


def rotate_horizontal_covariance(cov, planar_rotation, heading_sign):
    transform = np.eye(3)
    transform[:2,:2] = planar_rotation
    transform[2,2] = heading_sign
    # Project-only ABI: numeric values on unsupported diagonals are not trusted.
    full = -np.eye(6)
    full[np.ix_(HORIZONTAL_AXES,HORIZONTAL_AXES)] = transform@cov@transform.T
    return tuple(full.ravel())


def rotate_covariance(matrix, rotation):
    jacobian = np.zeros((6,6))
    jacobian[:3,:3] = jacobian[3:,3:] = rotation
    return tuple((jacobian@matrix@jacobian.T).ravel())


def _checked_vector(values, size):
    a = np.asarray(values,dtype=float)
    if a.shape!=(size,) or not np.isfinite(a).all():
        raise ValueError('invalid_state_components')
    return a


class _Svin2MotionGuard:
    """B0 10 Hz candidate thresholds. Native positions and speeds are both world-frame.

    Detect inconsistent steps before the controller follows them. Stable increments
    alone cannot certify global accuracy or restore an already shifted map.
    """
    STEP_M = .02
    WINDOW_M = .04
    WINDOW_NS = 500_000_000
    VELOCITY_SIGMA_M_S = .0075
    CLEAN_PAIRS = 3

    def __init__(self):
        self.last = None
        self.residuals = deque(maxlen=HISTORY_LIMIT)
        self.remaining = 0
        self.result = {}

    def check(self, source, twist):
        tick = source.stamp_ns
        if self.last and tick == self.last.stamp_ns:
            return self.result
        if self.last and tick < self.last.stamp_ns:
            raise ValueError('motion_stamp_regressed')
        sigma = float(np.sqrt(np.linalg.eigvalsh(twist[:2,:2])[-1]))
        step = window = 0.
        if self.last and tick-self.last.stamp_ns <= ODOM_MAX_AGE_NS:
            dt = (tick-self.last.stamp_ns)*1e-9
            delta = np.subtract(source.position[:2],self.last.position[:2])
            velocity = np.add(source.linear_velocity[:2],self.last.linear_velocity[:2])*.5
            residual = delta - velocity*dt
            self.residuals.append((tick,residual))
            while tick-self.residuals[0][0] >= self.WINDOW_NS:
                self.residuals.popleft()
            step = float(np.linalg.norm(residual))
            window = float(np.linalg.norm(sum(r for _,r in self.residuals)))
        else:
            self.residuals.clear()
            if self.remaining:
                self.remaining = self.CLEAN_PAIRS
        self.last = source
        reason = ('xy_step' if step>self.STEP_M else 'xy_window' if window>self.WINDOW_M
                  else 'xy_velocity_uncertain' if sigma>self.VELOCITY_SIGMA_M_S else None)
        if reason:
            self.remaining = self.CLEAN_PAIRS
            state = 'rejected'
        else:
            self.remaining = max(0,self.remaining-1)
            state = 'recovering' if self.remaining else 'nominal'
            reason = 'awaiting_clean_pairs' if self.remaining else 'consistent'
        self.result = dict(svin2_motion_guard=state,svin2_motion_reason=reason,
                           svin2_motion_step_m=step,svin2_motion_window_m=window,
                           svin2_motion_velocity_sigma_m_s=sigma)
        return self.result


class FeedbackContract:
    """Select exactly one source per process, with source/wall watchdogs.

    Input status/covariance gates are exact-source-time, not latest status.
    There is deliberately no automatic truth fallback or reconfiguration API.
    """

    def __init__(self, mode, *, truth_comparison=False, require_source_status=True,
                 allow_status_covariance=False, horizontal_marginals=False,
                 density=1031., gravity=9.81, session_id=None, svin2_motion_guard='0',
                 calibrate_covariance=False, require_aligned_datum=False):
        if mode not in MODES or (mode=='truth' and not truth_comparison):
            raise ValueError('truth is only available in an explicit comparison')
        if (not all(isfinite(x) and x>0 for x in (density,gravity)) or
                not isfinite(density*gravity)):
            raise ValueError('invalid pressure conversion')
        if horizontal_marginals and mode!='svin2':
            raise ValueError('horizontal marginals are only for explicit native SVIn2')
        if svin2_motion_guard not in ('0','1','monitor'):
            raise ValueError('invalid SVIn2 motion guard mode')
        if svin2_motion_guard!='0' and (mode!='svin2' or not require_source_status):
            raise ValueError('SVIn2 motion guard requires exact-stamp native feedback')
        self.svin2_motion_guard = svin2_motion_guard
        self.mode = mode
        self.require_source_status = require_source_status and mode!='truth'
        self.allow_status_covariance = allow_status_covariance
        self.horizontal_marginals = horizontal_marginals
        self.calibrate_covariance = bool(calibrate_covariance) and mode=='svin2'
        self.density, self.gravity = density,gravity
        self.clock = TimeContract(session_id=session_id)
        self.clock_wall_ns = None
        self.providers = {}
        self.require_aligned_datum = require_aligned_datum
        self.forward_pressure = True
        self._clear()

    def _clear(self):
        self.motion = _Svin2MotionGuard() if self.svin2_motion_guard!='0' else None
        self.odometry = OrderedDict()
        self.pressure = OrderedDict()
        self.quality = OrderedDict()
        self.anchor = None
        self.anchor_pressure_ns = None

    def observe_provider(self, stream, publisher_id):
        """Known publisher restart invalidates the clock and frame epoch."""
        if not publisher_id:
            return False
        previous = self.providers.get(stream)
        self.providers[stream] = publisher_id
        if previous is not None and previous!=publisher_id:
            self.clock.reset()
            self.clock_wall_ns = None
            self._clear()
            return True
        return False

    def observe_clock(self, stamp_ns, wall_ns):
        old_map, old_stamp = self.clock.clock_map_id, self.clock.clock_ns
        self.clock.observe_clock(stamp_ns)
        if self.clock.clock_map_id!=old_map:
            self._clear()
        if self.clock.clock_map_id!=old_map or self.clock.clock_ns>old_stamp:
            self.clock_wall_ns = wall_ns if self.clock.clock_ns>0 else None

    def _append(self, queue, stamp, value):
        if type(stamp) is not int or stamp<=0 or (self.clock.clock_ns and stamp>self.clock.clock_ns+FUTURE_SLOP_NS):
            return False
        if stamp in queue:
            return False  # A state cannot be rewritten after publication.
        queue[stamp] = value
        if len(queue)>HISTORY_LIMIT:
            queue.pop(min(queue))
        return True

    def observe_odom(self, mode, sample, wall_ns):
        return mode==self.mode and self._append(self.odometry,sample.stamp_ns,Sample(sample,wall_ns))

    def observe_pressure(self, sample, wall_ns):
        return self._append(self.pressure,sample.stamp_ns,Sample(sample,wall_ns))

    def observe_status(self, mode, status, wall_ns):
        if mode!=self.mode or not isinstance(status,dict):
            return False
        return self._append(self.quality,status.get('source_ns'),Sample(dict(status),wall_ns))

    def _live_clock(self, wall_ns):
        return self.clock_wall_ns is not None and 0<=wall_ns-self.clock_wall_ns<=CLOCK_WALL_MAX_NS

    def _time(self, stamp, wall_ns, stream, max_age):
        result = self.clock.classify(stamp,stream=stream,max_age_ns=max_age).as_dict()
        if self.clock_wall_ns is not None and not self._live_clock(wall_ns):
            result.update(time_status='invalid',reason='clock_wall_expired',sample_time_session_ns=None,
                          mapped_time_ns=None,time_uncertainty_ns=None,time_uncertainty_kind=None)
        return result

    def _pressure(self, wall_ns, at=None):
        latest = self.clock.clock_ns if at is None else at
        tick = max((t for t in self.pressure if t<=latest),default=None)
        meta = self._time(tick,wall_ns,'pressure',PRESSURE_MAX_AGE_NS)
        if tick is None:
            return None,meta,'no_pressure'
        entry = self.pressure[tick]
        p = entry.raw
        if (p.frame_id!=PRESSURE_FRAME or not isfinite(p.pressure_pa) or p.pressure_pa<=0 or
                not isfinite(p.variance_pa2) or p.variance_pa2<0):
            return None,meta,'invalid_pressure'
        if not 0<=wall_ns-entry.wall_receipt_ns<=SAMPLE_WALL_MAX_NS or meta['time_status']!='valid':
            return None,meta,'pressure_expired'
        return p,meta,'pressure_fresh'

    def emitted_pressure(self, wall_ns):
        """Only the currently admitted independent pressure sample."""
        return self._pressure(wall_ns)[0]

    def _normalized(self, odom, wall_ns, matrices, horizontal_only=False):
        p = _checked_vector(odom.position,3)
        q = _checked_vector(odom.quaternion,4)
        v = _checked_vector(odom.linear_velocity,3)
        w = _checked_vector(odom.angular_velocity,3)
        if abs(np.linalg.norm(q)-1)>1e-3:
            raise ValueError('invalid_state_components')
        rotation = Rotation.from_quat(q)
        if np.linalg.norm(rotation.apply([1.,0.,0.])[:2])<1e-8:
            raise ValueError('undefined_heading')
        native = self.mode=='svin2'
        expected = (odom.frame_id,odom.child_frame_id)
        if native and expected!=('world','world'):
            raise ValueError('unexpected_source_frame')
        if self.mode=='truth' and not (odom.frame_id=='world_ned' and odom.child_frame_id in (TRUTH_CHILD,BODY_FRAME)):
            raise ValueError('unexpected_source_frame')
        if self.mode=='fusion' and not (odom.frame_id in ('world_ned',LOCAL_FRAME) and odom.child_frame_id==BODY_FRAME):
            raise ValueError('unexpected_source_frame')

        if native:
            s = WorldOdom(odom.stamp_ns,tuple(p),tuple(q),tuple(v),tuple(w))
            if self.anchor is None:
                g,_,_ = self._pressure(wall_ns,at=odom.stamp_ns)
                if g is None or odom.stamp_ns-g.stamp_ns>120_000_000:
                    raise ValueError('waiting_for_causal_pressure_datum')
                # Never freeze the distance travelled since the last pressure
                # sample into a moving vehicle's local depth datum.
                if self.require_aligned_datum and g.stamp_ns!=odom.stamp_ns:
                    raise ValueError('waiting_for_aligned_pressure_datum')
                # Source-clock admission proves the sample has actually arrived. A
                # DDS burst can deliver it before /clock catches up with its stamp.
                self.anchor = LocalNedFeedback.anchor(s,GaugePressure(g.stamp_ns,self.clock.clock_ns,g.pressure_pa),
                    self.clock.clock_ns,density_kg_m3=self.density,gravity_m_s2=self.gravity,align_heading=True)
                self.anchor_pressure_ns = g.stamp_ns
            local = self.anchor.convert(s,self.clock.clock_ns)
            elapsed_covariance_s = max(0., (odom.stamp_ns - self.anchor.origin_stamp_ns) / 1e9)
            position,quaternion,linear,angular = local.position,local.orientation_xyzw,local.linear_body,local.angular_body
            pose_rotation,twist_rotation = self.anchor.local_from_world.as_matrix(),rotation.inv().as_matrix()
        else:
            if self.anchor is None:
                f = rotation.apply([1.,0.,0.])
                heading = Rotation.from_rotvec([0.,0.,-atan2(f[1],f[0])])
                self.anchor = (np.array([p[0],p[1],0.]),heading)
            origin,heading = self.anchor
            position,quaternion = heading.apply(p-origin),(heading*rotation).as_quat()
            linear,angular = v,w
            pose_rotation,twist_rotation = heading.as_matrix(),np.eye(3)
            elapsed_covariance_s = 0.
        if horizontal_only:
            forward = rotation.apply([1.,0.,0.])[:2]
            forward /= np.linalg.norm(forward)
            # Native world is Z-up. Body FRD right is clockwise in its XY plane.
            world_to_body_xy = np.array([forward,[forward[1],-forward[0]]])
            linear = (*world_to_body_xy@v[:2],0.)
            # Native Publisher rotates angular twist into world with the exact
            # raw orientation, so invert that operation before using body Z.
            angular = (0.,0.,float((twist_rotation@w)[2]))
            pose_covariance = rotate_horizontal_covariance(matrices[0],pose_rotation[:2,:2],-1.)
            if native and self.calibrate_covariance:
                full = np.asarray(pose_covariance).reshape(6, 6)
                axes = np.ix_([0, 1, 5], [0, 1, 5])
                full[axes] = calibrate_horizontal_covariance(full[axes], elapsed_covariance_s)
                pose_covariance = tuple(full.ravel())
            twist_covariance = rotate_horizontal_covariance(matrices[1],world_to_body_xy,1.)
        elif matrices is None:  # Explicit truth comparison. Never imply zero uncertainty about an estimate.
            pose_covariance,twist_covariance = odom.pose_covariance,odom.twist_covariance
        else:
            pose_covariance = rotate_covariance(matrices[0],pose_rotation)
            if native and self.calibrate_covariance:
                pose_covariance = tuple(calibrate_pose_covariance(pose_covariance, elapsed_covariance_s))
            twist_covariance = rotate_covariance(matrices[1],twist_rotation)
        return RawOdom(odom.stamp_ns,LOCAL_FRAME,BODY_FRAME,tuple(position),tuple(quaternion),tuple(linear),
                       tuple(angular),tuple(pose_covariance),tuple(twist_covariance))

    def evaluate(self, wall_ns):
        motion_status = {}
        pressure,pressure_meta,depth_reason = self._pressure(wall_ns)
        eligible = [t for t in self.odometry if t<=self.clock.clock_ns]
        if self.require_source_status and eligible:
            matched = [t for t in eligible if t in self.quality]
            # A not-yet-joined newer packet does not invalidate a prior fresh pair.
            # But once quality for that newer packet explicitly invalidates it,
            # it replaces the earlier valid state immediately.
            tick = max(matched) if matched else max(eligible)
        else:
            tick = max(eligible,default=None)
        time_meta = self._time(tick,wall_ns,'odometry',ODOM_MAX_AGE_NS)
        odometry,reason,origin,horizontal_only = None,'no_selected_odometry','not_reported',False
        if tick is not None:
            try:
                if time_meta['time_status']!='valid':
                    raise ValueError(time_meta['reason'])
                entry = self.odometry[tick]
                if not 0<=wall_ns-entry.wall_receipt_ns<=SAMPLE_WALL_MAX_NS:
                    raise ValueError('odom_wall_expired')
                source = entry.raw
                if self.mode=='truth':
                    matrices = None
                    origin = 'explicit_simulator_truth_comparison'
                else:
                    reported = self.quality.get(tick)
                    quality = reported.raw if reported is not None else None
                    if self.require_source_status and quality is None:
                        raise ValueError('waiting_for_matching_source_status')
                    if quality is not None:
                        valid = quality.get('horizontal_valid',quality.get('horizontal_control_valid'))
                        if valid is not True or reported.wall_receipt_ns>wall_ns or wall_ns-reported.wall_receipt_ns>SAMPLE_WALL_MAX_NS:
                            raise ValueError('estimator_reported_invalid')
                    horizontal_only = quality is not None and quality.get('horizontal_axes_only') is True
                    if horizontal_only:
                        if not self.horizontal_marginals:
                            raise ValueError('horizontal_marginals_not_enabled')
                        if (not isinstance(quality.get('covariance_source'),str) or not quality['covariance_source'].strip()):
                            raise ValueError('covariance_missing_or_invalid')
                        matrices = (horizontal_covariance(quality.get('pose_covariance')),
                                    horizontal_covariance(quality.get('twist_covariance')))
                        origin = quality['covariance_source']
                    else:
                        matrices,origin = self._full_covariance(source,quality)
                has_anchor = self.anchor is not None
                candidate = self._normalized(source,wall_ns,matrices,horizontal_only)
                if self.motion is not None:
                    motion_status = self.motion.check(source,matrices[1])
                    if self.svin2_motion_guard=='1' and motion_status['svin2_motion_guard']!='nominal':
                        if not has_anchor:
                            self.anchor = self.anchor_pressure_ns = None
                        raise ValueError('svin2_motion_'+motion_status['svin2_motion_reason'])
                odometry = candidate
                reason = 'selected_source_admitted'
            except (ValueError,TypeError) as error:
                reason = str(error)
        supported_axes = (list(HORIZONTAL_AXES) if horizontal_only else list(range(6))) if odometry else []
        sz = self.density*self.gravity
        depth = pressure.pressure_pa/sz if pressure else None
        status = dict(time_meta,reason=reason,time_reason=time_meta['reason'],feedback_source=self.mode,source_ns=tick,
                      source_clock_ns=self.clock.clock_ns,frame_id=LOCAL_FRAME,child_frame_id=BODY_FRAME,
                      horizontal_valid=odometry is not None,full_state_valid=odometry is not None and not horizontal_only,
                      horizontal_axes_only=horizontal_only,pose_valid_axes=supported_axes,twist_valid_axes=supported_axes,
                      depth_valid=pressure is not None,
                      depth_m=depth, depth_source_ns=pressure.stamp_ns if pressure else pressure_meta['sample_time_raw_ns'],
                      depth_reason=depth_reason,depth_time_meta=pressure_meta,
                      depth_variance_m2=pressure.variance_pa2/(sz*sz) if pressure and pressure.variance_pa2>0 else None,
                      svin2_pressure_forwarding=pressure is not None and self.forward_pressure,
                      covariance_source=origin, covariance_calibrated=self.calibrate_covariance,
                      truth_comparison=self.mode=='truth',
                      pressure_datum_ns=self.anchor_pressure_ns)
        status.update(motion_status)
        return Snapshot(status,odometry)

    def _full_covariance(self, source, quality):
        try:
            return (covariance(source.pose_covariance),covariance(source.twist_covariance)),'selected_estimator_odometry'
        except (ValueError,TypeError):
            if (not self.allow_status_covariance or quality is None or
                    not isinstance(quality.get('covariance_source'),str) or not quality['covariance_source'].strip()):
                raise ValueError('covariance_missing_or_invalid') from None
            return (covariance(quality.get('pose_covariance')),covariance(quality.get('twist_covariance'))),quality['covariance_source']
