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
TASK_SECONDS = float(KNOTS[-1, 0])
T2_SECTOR = (-32, 16)
SONAR_STREAM_WALL_LIMIT_S = .5
ZERO_WRENCH_TAIL_S = 3.


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:, 0], t, side='right') - 1, 0, len(KNOTS) - 2))
    (t0, right0), (t1, right1) = KNOTS[i:i+2]
    right = right0 + (.5 - .5*cos(pi*(t-t0)/(t1-t0)))*(right1-right0)
    return np.array([anchor[0]-right*sin(anchor[3]), anchor[1]+right*cos(anchor[3]),
                     anchor[2], anchor[3]])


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

    sys.path.insert(0, str(survey.ROOT/'stage2'))
    sys.path.insert(0, str(survey.PHASE2))
    import pilot
    from ping360_stream import old
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class BeamGuardPilot(pilot.Pilot):
        def __init__(self, args, trace):
            super().__init__(args, trace)
            active_threshold = TRIAL_STANDOFF_M if proof is not None else threshold
            self.standoff = Standoff(threshold=active_threshold, bearing_bounds=T2_SECTOR)
            self.last_sonar_wall = None
            self.standoff_started = None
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
            if state == 'would_veto_approach':
                trigger = self.standoff.trigger
                self.standoff_started = self.tick or trigger.stamp_ns
                # Zero wrench is not braking or position hold in current.
                self.send()
                self.report('sonar_standoff_requested', beam_source_ns=trigger.stamp_ns,
                            beam_range_m=trigger.range_m, bearing_bin=trigger.last_bearing_bin,
                            adjacent_beams=trigger.count, standoff_m=self.standoff.threshold)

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
    survey.reference = reference
    survey.within_corridor = within_corridor
    survey.TASK_SECONDS = TASK_SECONDS
    return survey.main()


if __name__ == '__main__':
    raise SystemExit(main())
