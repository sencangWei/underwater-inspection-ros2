"""Source-clock station-hold references for the isolated manual simulator.

The ROS adapter is responsible for joining the admitted horizontal pose, Bar30
depth, flight-controller yaw and horizontal velocity. This core never emits
force. In brake/return/hold the velocity reference and direction veto must
remain authoritative, even if the downstream loop also uses the locked pose.
"""

from collections.abc import Callable
from dataclasses import dataclass
from math import exp, hypot, isfinite

NE = tuple[float, float]
Axes = tuple[float, float, float, float]  # surge, sway, heave, yaw
ZERO = (0., 0.)
NS = 1_000_000_000
CONTROL_INTERVAL_S = .02  # Phase 4 50 Hz control loop.

def horizontal_brake_force(body_velocity, gain, force_limit):
    """Proportional damping only, so braking has no stored force at zero speed."""
    return tuple(max(-force_limit,min(force_limit,-k*v)) if v else 0.
                 for v,k in zip(body_velocity,gain))


def brake_force_with_near_zero_guard(body_velocity, requested, gain, limit, low, high):
    """Blend out stored PI force near zero, and never push along measured motion."""
    damping = horizontal_brake_force(body_velocity,gain,limit)
    forces = []
    for v,command,proportional in zip(body_velocity,requested,damping):
        weight = min(1.,max(0.,(abs(v)-low)/(high-low))) if v*command<0. else 0.
        forces.append(weight*command+(1.-weight)*proportional)
    return tuple(forces)


def reset_velocity_integrators(controller, *, carry_sway=False):
    """Clear stored forward thrust. Preserve an unchanged zero-sway loop only when requested."""
    sway = controller.integral[1] if carry_sway else 0.
    controller.reset()
    controller.integral[1] = sway


@dataclass(frozen=True)
class StationHoldConfig:
    # Containment/design defaults for simulation bringup, not tuned hardware gains.
    joystick_deadzone: float = .08
    input_max_age_ns: int = 250_000_000
    pose_max_age_ns: int = 250_000_000
    velocity_max_age_ns: int = 250_000_000
    brake_exit_mps: float = .05
    rebrake_mps: float = .09  # Hold or zero translation reference.
    return_rebrake_mps: float = .20
    brake_dwell_ns: int = 300_000_000
    brake_timeout_ns: int = 5_000_000_000
    speed_filter_tau_s: float = .12
    arrival_radius_m: float = .05
    return_gain_per_s: float = 1.
    return_speed_mps: float = .15
    return_accel_mps2: float = .25

    def __post_init__(self):
        times = (self.input_max_age_ns, self.pose_max_age_ns,
                 self.velocity_max_age_ns, self.brake_dwell_ns, self.brake_timeout_ns)
        values = (self.joystick_deadzone, self.brake_exit_mps, self.rebrake_mps,
                  self.return_rebrake_mps,
                  self.speed_filter_tau_s, self.arrival_radius_m, self.return_gain_per_s,
                  self.return_speed_mps, self.return_accel_mps2)
        if not (all(type(t) is int and t>0 for t in times)
                and all(isfinite(x) and x>0 for x in values)
                and self.joystick_deadzone < 1.
                and self.brake_exit_mps < self.rebrake_mps < self.return_rebrake_mps
                and self.return_speed_mps < self.return_rebrake_mps
                and self.brake_dwell_ns < self.brake_timeout_ns):
            raise ValueError('invalid station hold configuration')


@dataclass(frozen=True)
class JoystickSample:
    stamp_ns: int
    axes: Axes


@dataclass(frozen=True)
class PoseSample:
    stamp_ns: int
    epoch: str
    ne_m: NE
    depth_m: float
    yaw_rad: float


@dataclass(frozen=True)
class VelocitySample:
    stamp_ns: int
    epoch: str
    ne_mps: NE


@dataclass(frozen=True)
class HoldCommand:
    mode: str
    reason: str
    velocity_ne_mps: NE = ZERO
    target: PoseSample | None = None
    reset_integrators: bool = False
    manual_axes: Axes | None = None
    translation_permitted: bool = False
    filtered_speed_mps: float | None = None


def fresh(stamp, now, max_age):
    return type(stamp) is int and stamp>0 and 0<=now-stamp<=max_age


def finite_vector(values, size):
    try:
        return len(values)==size and all(isfinite(v) for v in values)
    except (TypeError, ValueError, OverflowError):
        return False


class StationHold:
    """Accept a new off-centre to centre edge, never a cached centred input."""

    def __init__(self, config=StationHoldConfig()):
        self.config = config
        self._now = None
        self._joystick = None
        self._edge_armed = False
        self._epoch = None
        self._clear_hold()

    def _clear_hold(self):
        self._target = None
        self._mode = 'manual'
        self._brake_ns = None
        self._low_since = None
        self._speed_stamp = None
        self._speed_raw = None
        self._speed = None
        self._command = ZERO

    def _abort(self, reason, manual_axes=None, *, edge=False):
        reset = self._target is not None
        self._clear_hold()
        self._edge_armed = edge
        return HoldCommand('manual', reason, reset_integrators=reset, manual_axes=manual_axes)

    def _pose_ok(self, sample, now):
        return (isinstance(sample, PoseSample) and isinstance(sample.epoch, str) and bool(sample.epoch)
                and fresh(sample.stamp_ns,now,self.config.pose_max_age_ns)
                and finite_vector(sample.ne_m,2)
                and finite_vector((sample.depth_m,sample.yaw_rad),2))

    def _speed_ok(self, sample, now):
        return (isinstance(sample, VelocitySample) and isinstance(sample.epoch, str) and bool(sample.epoch)
                and fresh(sample.stamp_ns,now,self.config.velocity_max_age_ns)
                and finite_vector(sample.ne_mps,2))

    def _start_brake(self, now):
        self._mode = 'brake'
        self._brake_ns = now
        self._low_since = None
        self._command = ZERO

    def pause_feedback(self):
        """A neutral cycle breaks speed dwell and the velocity ramp, not the lock."""
        self._low_since = None
        self._speed_stamp = self._speed_raw = self._speed = None
        self._command = ZERO

    def _automatic(self, reason, *, reset=False, permitted=False):
        return HoldCommand(self._mode, reason, self._command, self._target,
                           reset, translation_permitted=permitted, filtered_speed_mps=self._speed)

    def step(self, now_ns, joystick, pose, velocity, *, enabled,
             can_move: Callable[[NE], bool] | None = None, trigger_pose=None):
        """Advance one cycle. can_move authorizes the specific NED velocity sent.

        Pass None for missing/unadmitted measurements. If separately acquired
        sources are time-aligned to the release, pass that snapshot as
        trigger_pose with the exact joystick source stamp. No latch is made
        from a merely recent rather than aligned pose.
        """
        cfg = self.config
        previous_now = self._now
        if type(now_ns) is not int or now_ns<=0 or (previous_now is not None and now_ns<previous_now):
            self._now, self._joystick, self._epoch = None, None, None
            return self._abort('invalid_source_clock')
        self._now = now_ns

        if (not isinstance(joystick, JoystickSample)
                or not fresh(joystick.stamp_ns,now_ns,cfg.input_max_age_ns)
                or not finite_vector(joystick.axes,4) or any(abs(v)>1. for v in joystick.axes)):
            return self._abort('invalid_or_stale_joystick')
        old = self._joystick
        is_new = old is None or joystick.stamp_ns>old.stamp_ns
        axes = tuple(joystick.axes)
        if old is not None and (joystick.stamp_ns<old.stamp_ns
                                or (not is_new and axes != old.axes)):
            return self._abort('inconsistent_joystick_stamp')
        if is_new:
            if old is not None and joystick.stamp_ns-old.stamp_ns>cfg.input_max_age_ns:
                self._edge_armed = False
            self._joystick = JoystickSample(joystick.stamp_ns,axes)

        pressed = any(abs(v)>cfg.joystick_deadzone for v in axes)
        pose_ok = self._pose_ok(pose, now_ns)
        speed_ok = self._speed_ok(velocity, now_ns)
        epoch = pose.epoch if pose_ok else velocity.epoch if speed_ok else None
        if self._epoch is not None and epoch is not None and epoch!=self._epoch:
            self._epoch = epoch
            return self._abort('estimator_epoch_changed',axes if pressed else None)
        if epoch is not None:
            self._epoch = epoch

        if not enabled:
            return self._abort('auxiliary_disabled',axes)
        if pressed:
            return self._abort('manual_takeover' if self._target else 'manual',
                               axes,edge=is_new or self._edge_armed)

        released = is_new and self._edge_armed
        self._edge_armed = False
        if self._target is None and not released:
            return HoldCommand('manual','no_fresh_release_edge',manual_axes=(0.,0.,0.,0.))
        if not pose_ok or not speed_ok or pose.epoch!=velocity.epoch:
            return self._abort('invalid_or_stale_feedback')

        raw_speed = hypot(*velocity.ne_mps)
        if not isfinite(raw_speed):
            return self._abort('invalid_or_stale_feedback')
        if self._speed_stamp is not None and (velocity.stamp_ns<self._speed_stamp
                or (velocity.stamp_ns==self._speed_stamp and raw_speed!=self._speed_raw)):
            return self._abort('inconsistent_velocity_stamp')
        new_speed_sample = self._speed_stamp!=velocity.stamp_ns
        if new_speed_sample:
            delta = None if self._speed_stamp is None else velocity.stamp_ns-self._speed_stamp
            if delta is None or delta>cfg.velocity_max_age_ns:
                self._speed = raw_speed
                self._low_since = None
            else:
                alpha = 1.-exp(-delta/(NS*cfg.speed_filter_tau_s))
                self._speed += alpha*(raw_speed-self._speed)
            self._speed_stamp, self._speed_raw = velocity.stamp_ns, raw_speed

        if released:
            snapshot = pose if trigger_pose is None else trigger_pose
            if (not self._pose_ok(snapshot,now_ns) or snapshot.epoch!=pose.epoch
                    or snapshot.stamp_ns!=joystick.stamp_ns):
                return self._abort('release_pose_not_aligned')
            self._target = PoseSample(snapshot.stamp_ns,snapshot.epoch,tuple(snapshot.ne_m),
                                      snapshot.depth_m,snapshot.yaw_rad)
            self._start_brake(now_ns)
            return self._automatic('locked_on_release',reset=True)

        # Normal commanded return can exceed the hold disturbance threshold.
        # A hold or vetoed (zero-reference) return retains the tighter guard.
        overspeed = (cfg.return_rebrake_mps if self._mode=='return' and self._command!=ZERO
                     else cfg.rebrake_mps)
        if self._mode!='brake' and self._speed>=overspeed:
            self._start_brake(now_ns)
            return self._automatic('rebrake')

        if self._mode=='brake':
            if now_ns-self._brake_ns>=cfg.brake_timeout_ns:
                return self._abort('brake_timeout')
            # Distinct admitted samples, not control ticks, establish the dwell.
            if new_speed_sample and velocity.stamp_ns>=self._brake_ns:
                if self._speed>=cfg.brake_exit_mps:
                    self._low_since = None
                elif self._low_since is None:
                    self._low_since = velocity.stamp_ns
                elif velocity.stamp_ns-self._low_since>=cfg.brake_dwell_ns:
                    self._mode = 'return'
            if self._mode=='brake':
                return self._automatic('braking')

        dx,dy = (goal-current for goal,current in zip(self._target.ne_m,pose.ne_m))
        distance = hypot(dx,dy)
        if distance<=cfg.arrival_radius_m and self._speed<cfg.brake_exit_mps:
            self._mode = 'hold'
        if distance:
            target_speed = min(distance*cfg.return_gain_per_s,cfg.return_speed_mps)
            desired = (dx*target_speed/distance,dy*target_speed/distance)
        else:
            desired = ZERO
        dt = 0. if previous_now is None else min((now_ns-previous_now)/NS,CONTROL_INTERVAL_S)
        change = tuple(w-v for w,v in zip(desired,self._command))
        change_length = hypot(*change)
        fraction = min(1.,cfg.return_accel_mps2*dt/change_length) if change_length else 0.
        command = tuple(v+fraction*d for v,d in zip(self._command,change))
        # A veto removes output immediately rather than slewing toward zero.
        direction = command if command!=ZERO else desired
        if direction!=ZERO and (can_move is None or can_move(direction) is not True):
            self._command = ZERO
            return self._automatic('return_direction_restricted')
        self._command = command
        return self._automatic('holding' if self._mode=='hold' else 'returning',permitted=True)


__all__ = ["CONTROL_INTERVAL_S", "HoldCommand", "JoystickSample", "NS", "PoseSample", "StationHold", "StationHoldConfig", "VelocitySample", "ZERO", "brake_force_with_near_zero_guard", "finite_vector", "fresh", "horizontal_brake_force", "reset_velocity_integrators"]
