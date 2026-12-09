"""B0 simulation-only overlapping survey of the two pillars, in local coordinates."""

from math import cos, pi, sin
import os

import numpy as np

import contour_multiview_reference as pilot


TASK_SECONDS = 62.
# Task seconds, anchor-forward, anchor-right, anchor-down, relative yaw.
KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (16., 1.8, 1.55, 0., -.18),
    (23., 1.8, 1.57, 0., -.18),
    (37., 3.15, 1.80, 0., .24),
    (46., 3.65, 1.72, 0., .31),
    (55., 3.65, 2.55, 0., -.02),
    (TASK_SECONDS, 3.65, 2.55, 0., -.02),
))


def reference(anchor, elapsed):
    t = float(np.clip(elapsed,0.,TASK_SECONDS))
    i = int(np.clip(np.searchsorted(KNOTS[:,0],t,side='right')-1,0,len(KNOTS)-2))
    a,b = KNOTS[i:i+2]
    s = .5-.5*cos(pi*(t-a[0])/(b[0]-a[0]))
    x,y,z,yaw = a[1:]+s*(b[1:]-a[1:])
    c,d = cos(anchor[3]),sin(anchor[3])
    return np.array([anchor[0]+c*x-d*y,anchor[1]+d*x+c*y,anchor[2]+z,anchor[3]+yaw])


def within_corridor(anchor, pose):
    dx,dy = pose[:2]-anchor[:2]
    c,d = cos(anchor[3]),sin(anchor[3])
    fwd,right = c*dx+d*dy,-d*dx+c*dy
    down = pose[2]-anchor[2]
    return (-.35<=fwd<=4.05 and -.35<=right<=2.95 and -.45<=down<=.45
            and (fwd<=2.4 or right>=1.35))


def main():
    if os.environ.get('STAGE3_SIDE_PILLAR_SURVEY')!='1':
        raise SystemExit('use the isolated B0 side-pillar survey runner')
    pilot.reference = reference
    pilot.within_corridor = within_corridor
    pilot.TASK_SECONDS = TASK_SECONDS
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
