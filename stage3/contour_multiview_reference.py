"""B0 crate east-to-north survey with separate shallow and deeper viewpoints."""

from math import cos, pi, sin
import json
import os
import sys
import time

import numpy as np

import contour_survey_reference as qualified_pilot


TASK_SECONDS = 60.
# Time, forward, right, down, relative yaw (m, rad). This is a local pilot
# reference, not a scene pose or a replacement for the admission watchdog.
KNOTS = np.array(((0., 0., 0., 0., 0.),
                  (14., .72, -.92, 0., -.89),
                  (31., 2.10, -1.05, -.69, -1.51),
                  (37., 2.10, -1.05, -.69, -1.51),
                  (49., 3.00, -1.24, .16, -2.10),
                  (55., 3.20, -1.37, .56, -2.26),
                  (TASK_SECONDS, 3.20, -1.37, .56, -2.26)))


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:, 0], t, side='right')-1, 0, len(KNOTS)-2))
    lo, hi = KNOTS[i:i+2]
    a = (t-lo[0]) / (hi[0]-lo[0])
    x, y, z, yaw = lo[1:] + (.5-.5*cos(pi*a))*(hi[1:]-lo[1:])
    heading = anchor[3]
    return np.array([anchor[0] + x*cos(heading)-y*sin(heading),
                     anchor[1] + x*sin(heading)+y*cos(heading),
                     anchor[2] + z, heading+yaw])


def within_corridor(anchor, pose):
    dx, dy = pose[:2]-anchor[:2]
    fwd = dx*cos(anchor[3])+dy*sin(anchor[3])
    right = -dx*sin(anchor[3])+dy*cos(anchor[3])
    down = pose[2]-anchor[2]
    # As the corridor arrives beside the crate, forbid drifting left toward
    # its face or right toward the pillar. Prior contact guards stay active.
    return (-.35 <= fwd <= 3.54 and -1.65 <= right <= .35 and
            -1.05 <= down <= .90 and (fwd <= 1.2 or right <= -.55) and
            (fwd >= 2.79 or right >= -1.42) and (fwd <= 2.98 or right <= -1.16))


def main(*, setup_position=None):
    if os.environ.get('STAGE3_MULTIVIEW_SURVEY') != '1':
        raise SystemExit('use the isolated stage-three multiview runner')
    sys.path.insert(0, str(qualified_pilot.ROOT / 'src/b0/adapters/ros2'))
    import pilot

    trace_receipt = os.environ.get('STAGE3_TRACE_PILOT_RECEIPT') == '1'

    class ClockAuditPilot(pilot.Pilot):
        if trace_receipt:
            def on_odom(self, msg):
                received = time.time_ns()
                super().on_odom(msg)
                # File only. No extra ROS events or changes to admission.
                self.trace.write(json.dumps(dict(event='odom_receipt', source_ns=self.tick,
                                                 stamp_ns=pilot.stamp(msg.header.stamp),
                                                 receipt_wall_ns=received)) + '\n')

        def on_clock(self, msg):
            tick = pilot.stamp(msg.clock)
            if self.tick and tick < self.tick:
                self.report('survey_clock_regression', incoming_source_ns=tick)
            super().on_clock(msg)

        def step(self):
            # Diagnosis only. The pilot still sets exit status and sends zero.
            age = time.monotonic()-self.wall_tick
            if self.tick and (self.bad_clock or age > .5):
                self.report('survey_clock_watchdog', callback_age_seconds=age, regressed=self.bad_clock)
            super().step()

    pilot.Pilot = ClockAuditPilot
    qualified_pilot.reference = reference
    qualified_pilot.within_corridor = within_corridor
    qualified_pilot.TASK_SECONDS = TASK_SECONDS
    return qualified_pilot.main(setup_position=setup_position)


if __name__ == '__main__':
    raise SystemExit(main())
