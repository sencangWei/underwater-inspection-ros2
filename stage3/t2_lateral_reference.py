"""Fixed-heading lateral route for the isolated T2 guarded simulator run."""

from math import cos, pi, sin
import os
import sys
import time

import numpy as np

import contour_survey_reference as survey
from t2_sonar_approach_shadow import Standoff, TRIAL_STANDOFF_M


SPAWN_YAW_DEG = 17.
# Rightward displacement. Head stays fixed and there is no commanded advance.
KNOTS = np.array(((0., 0.), (5., 0.), (15., .35), (19., .35),
                  (28., .05), (33., .05)))
# Mission time (pauses excluded) and relative yaw degrees. This keeps the
# original acoustic scan width while turning it back toward the main pillar.
RECENTER_KNOTS = np.array(((0., 0.), (3., -5.), (7., -12.), (10., -15.)))
TASK_SECONDS = float(KNOTS[-1, 0])
T2_SECTOR = (-32, 16)
SONAR_STREAM_WALL_LIMIT_S = .5
ZERO_WRENCH_TAIL_S = 3.


def smooth_knots(knots, elapsed):
    t = float(np.clip(elapsed, knots[0, 0], knots[-1, 0]))
    i = int(np.clip(np.searchsorted(knots[:, 0], t, side='right')-1, 0, len(knots)-2))
    (t0, x0), (t1, x1) = knots[i:i+2]
    return x0 + (.5-.5*cos(pi*(t-t0)/(t1-t0)))*(x1-x0)


def reference(anchor, elapsed, *, recenter=False):
    right = smooth_knots(KNOTS, elapsed)
    yaw_delta = np.radians(smooth_knots(RECENTER_KNOTS, elapsed)) if recenter else 0.
    return np.array([anchor[0]-right*sin(anchor[3]), anchor[1]+right*cos(anchor[3]),
                     anchor[2], anchor[3]+yaw_delta])


def within_corridor(anchor, pose):
    dn, de = pose[:2] - anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    forward, right = dn*c+de*s, -dn*s+de*c
    return -.60 <= forward <= .60 and -.60 <= right <= 1.10


def main():
    if (os.environ.get('STAGE3_T2_LATERAL_CAPTURE') != '1'
            or os.environ.get('STAGE2_ACCEPTANCE') != '1'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise SystemExit('use the isolated local T2 lateral simulator runner')
    threshold = float(os.environ.get('STAGE3_T2_STANDOFF_M', TRIAL_STANDOFF_M))
    if not np.isfinite(threshold) or not TRIAL_STANDOFF_M <= threshold <= 8.:
        raise SystemExit('the simulation stand-off must be between 2 and 8 m')
    proof_raw = os.environ.get('STAGE3_T2_STANDOFF_PROOF_S')
    proof = float(proof_raw) if proof_raw else None
    if proof is not None and (not 5. <= proof <= 10. or threshold <= TRIAL_STANDOFF_M):
        raise SystemExit('use an early-veto proof time with a higher stand-off')
    use_brake = os.environ.get('STAGE3_T2_ACTIVE_BRAKE_PROOF') == '1'
    recenter = os.environ.get('STAGE3_T2_RECENTER_PROOF') == '1'
    if use_brake and proof is None:
        raise SystemExit('active braking is isolated to the simulated early veto')
    if recenter and (proof is not None or threshold != TRIAL_STANDOFF_M):
        raise SystemExit('recenter must keep the original 2 m veto')

    sys.path.insert(0, str(survey.ROOT/'stage2'))
    sys.path.insert(0, str(survey.PHASE2))
    import pilot
    from ping360_stream import old
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    if use_brake:
        from t2_active_brake import ActiveBrake

    class BeamGuardPilot(pilot.Pilot):
        def __init__(self, args, trace):
            super().__init__(args, trace)
            active_threshold = TRIAL_STANDOFF_M if proof is not None else threshold
            self.standoff = Standoff(threshold=active_threshold, bearing_bounds=T2_SECTOR)
            self.last_sonar_wall = None
            self.standoff_started = None
            self.active_brake = None
            self.last_brake_reason = None
            self.create_subscription(LaserScan, old.SONAR, self.on_sonar, qos_profile_sensor_data)

        def on_sonar(self, msg):
            if self.exit_code is not None:
                return
            try:
                row = old.native_rows([msg])[0]
                state = self.standoff.step(row)
            except ValueError as exc:
                self.abort('sonar_beam_input_invalid', detail=str(exc))
                return
            self.last_sonar_wall = time.monotonic()
            if (self.active_brake is not None and T2_SECTOR[0] <= row['bearing_bin'] <= T2_SECTOR[1]
                    and row['range_m'] is not None and row['range_m'] <= TRIAL_STANDOFF_M):
                self.active_brake = None
                self.send()
                self.report('active_brake_cancelled', reason='native_near_range',
                            beam_source_ns=row['stamp_ns'], beam_range_m=row['range_m'])
            if state == 'would_veto_approach':
                trigger = self.standoff.trigger
                self.standoff_started = self.tick or trigger.stamp_ns
                if (use_brake and self.standoff.threshold > TRIAL_STANDOFF_M
                        and trigger.range_m > TRIAL_STANDOFF_M):
                    self.active_brake = ActiveBrake(self.standoff_started)
                # Zero wrench is not braking or position hold in current.
                self.send()
                self.report('sonar_standoff_requested', beam_source_ns=trigger.stamp_ns,
                            beam_range_m=trigger.range_m, bearing_bin=trigger.last_bearing_bin,
                            adjacent_beams=trigger.count, standoff_m=self.standoff.threshold,
                            active_brake=self.active_brake is not None)

        def step(self):
            now = time.monotonic()
            if not self.tick or self.bad_clock or now-self.wall_tick > .5:
                return super().step()  # keep the original clock fail-closed path
            require_sonar = (self.standoff_started is not None or
                             (self.first is not None and self.tick-self.first >= 2*pilot.NS))
            if require_sonar and (self.last_sonar_wall is None or
                                  now-self.last_sonar_wall > SONAR_STREAM_WALL_LIMIT_S):
                self.abort('sonar_beam_stream_stale')
                return
            if self.standoff_started is not None:
                if self.tick-self.standoff_started >= ZERO_WRENCH_TAIL_S*pilot.NS:
                    self.abort('sonar_standoff')
                elif self.active_brake is not None:
                    sample = self.admitted()
                    if sample is None:
                        result = self.active_brake.command(self.tick)
                    else:
                        _, velocity, stamp = sample
                        result = self.active_brake.command(
                            self.tick, stamp_ns=stamp, velocity_body_xy=velocity[:2], status=self.health.get(stamp))
                    if result.reason != self.last_brake_reason:
                        self.report('active_brake_state', reason=result.reason)
                        self.last_brake_reason = result.reason
                    self.send(result.fx_n, result.fy_n)
                else:
                    self.send()
                return
            if (proof is not None and self.started is not None
                    and self.tick-self.started >= proof*pilot.NS and self.standoff.threshold < threshold):
                self.standoff.threshold, self.standoff.streak = threshold, 0
                self.report('sonar_standoff_probe_armed', standoff_m=threshold)
            super().step()

    # SurveyPilot is subsequently layered on top, retaining contact/corridor
    # aborts. The Stage 2 base still performs every state/clock check.
    pilot.Pilot = BeamGuardPilot
    survey.reference = lambda anchor, elapsed: reference(anchor, elapsed, recenter=recenter)
    survey.within_corridor = within_corridor
    survey.TASK_SECONDS = TASK_SECONDS
    return survey.main()


if __name__ == '__main__':
    raise SystemExit(main())
