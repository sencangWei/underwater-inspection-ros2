"""Isolated B0 lateral survey reference. Reuse the qualified Stage 2 pilot."""

import argparse
from math import cos, pi, sin
import os
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PHASE2 = ROOT / 'evidence/phase2/stage2-acceptance-20261208'
CONTACTS = ('seafloor', 'inspection_panel', 'panel_frame',
            'pillar_main', 'pillar_side', 'storage_crate')
TASK_SECONDS = 40.
# Elapsed time, forward, right, relative heading. metres and radians.
KNOTS = np.array(((0., 0., 0., 0.),
                  (11., .40, -.90, -.29),
                  (25., .75, -2.00, -.48),
                  (35., .75, -2.70, .05),
                  (TASK_SECONDS, .75, -2.70, .05)))


def reference(anchor, elapsed):
    time_s = float(np.clip(elapsed, KNOTS[0, 0], TASK_SECONDS))
    j = int(np.clip(np.searchsorted(KNOTS[:, 0], time_s, side='right')-1, 0, len(KNOTS)-2))
    left, right = KNOTS[j:j+2]
    a = (time_s-left[0]) / (right[0]-left[0])
    forward, lateral, yaw = left[1:] + (.5-.5*cos(pi*a))*(right[1:]-left[1:])
    heading = anchor[3]
    return np.array([anchor[0] + forward*cos(heading)-lateral*sin(heading),
                     anchor[1] + forward*sin(heading)+lateral*cos(heading),
                     anchor[2], heading+yaw])


def within_corridor(anchor, pose):
    dx, dy = pose[:2]-anchor[:2]
    fwd = dx*cos(anchor[3])+dy*sin(anchor[3])
    right = -dx*sin(anchor[3])+dy*cos(anchor[3])
    return -.35 <= fwd <= 1.14 and -3.15 <= right <= .35


def main(*, setup_position=None):
    ap = argparse.ArgumentParser(add_help=False)
    selected = 'fusion' if os.environ.get('STAGE3_B1_FIDUCIAL_AID') == '1' else 'svin2'
    ap.add_argument('--feedback-source', choices=(selected,), required=True)
    args, _ = ap.parse_known_args()
    if (args.feedback_source != selected or os.environ.get('STAGE3_CONTOUR_SURVEY') != '1'
            or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
        raise SystemExit('isolated selected-estimate survey runner required')
    sys.path.insert(0, str(ROOT / 'src/b0/adapters/ros2'))
    import pilot
    from visualization_msgs.msg import Marker

    class SurveyPilot(pilot.Pilot):
        def __init__(self, args, trace):
            super().__init__(args, trace)
            if setup_position is not None:
                setup_position(self)
            for obstacle in CONTACTS:
                self.create_subscription(Marker, '/inspection/contact/'+obstacle, self.on_contact, 10)

        def abort(self, reason, **data):
            if self.exit_code is None:
                self.send()
                self.report('run_failed', reason=reason, **data)
                self.exit_code = 2

        def on_contact(self, msg):
            self.abort('scene_contact', contact=msg.ns)

        def step(self):
            if self.exit_code is not None:
                return
            if self.finished is not None and hasattr(self,'after_survey'):
                return self.after_survey()
            state = self.admitted() if self.anchor is not None else None
            try:
                raw_state = self.raw_admitted()
            except AttributeError:
                raw_state = None
            # Prefer the map-frame pose (map->odom applied, e.g. verified Echo
            # relocalization) for the corridor check; fall back to raw SVIn2.
            corridor_fn = getattr(self, 'corridor_admitted', None)
            corridor_state = corridor_fn() if corridor_fn is not None else None
            if corridor_state is None:
                corridor_state = raw_state if raw_state is not None else state
            if self.finished is None and self.anchor is not None and corridor_state is not None and not within_corridor(self.anchor, corridor_state[0]):
                self.abort('survey_corridor_exceeded', position_local=corridor_state[0][:3].tolist())
                return
            super().step()

    pilot.Pilot = SurveyPilot
    pilot.reference = reference
    pilot.TASK_SECONDS = TASK_SECONDS
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
