"""Slow straight out-and-back pass toward the T2 pillar with fixed heading."""

from math import cos, pi, sin
import os

import numpy as np

import contour_survey_reference as survey


# Keep the landmark in the same Ping360 sector. Observe at +0.30 m,
# leave slowly, then return to that same commanded viewpoint and hold.
KNOTS = np.array(((0., 0.), (5., .30), (10., .30), (18., .78),
                  (20., .78), (28., .30), (33., .30)))
TASK_SECONDS = float(KNOTS[-1, 0])


def reference(anchor, elapsed):
    t = float(np.clip(elapsed, 0., TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:, 0], t, side='right') - 1, 0, len(KNOTS) - 2))
    (ts, xs), (te, xe) = KNOTS[i:i+2]
    d = xs + (.5 - .5*cos(pi*(t-ts)/(te-ts)))*(xe-xs)
    return np.array([anchor[0] + d*cos(anchor[3]), anchor[1] + d*sin(anchor[3]),
                     anchor[2], anchor[3]])


def within_corridor(anchor, pose):
    dx, dy = pose[:2] - anchor[:2]
    c, s = cos(anchor[3]), sin(anchor[3])
    ahead, right = dx*c + dy*s, -dx*s + dy*c
    # Allow eastward motion with the fixed T2 current but stay well short
    # of the pillar in northing and clear of the crate to port.
    return -.60 <= ahead <= 1.55 and -1.10 <= right <= 3.40


def main():
    if os.environ.get('STAGE3_T2_REVISIT') != '1':
        raise SystemExit('use the isolated T2 revisit runner')
    survey.reference = reference
    survey.within_corridor = within_corridor
    survey.TASK_SECONDS = TASK_SECONDS
    return survey.main()


if __name__ == '__main__':
    raise SystemExit(main())
