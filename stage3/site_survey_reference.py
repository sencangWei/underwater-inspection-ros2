"""B0 scripted full-site survey. Coordinates are local NED relative to startup."""
from math import cos, sin
import numpy as np
from scipy.interpolate import PchipInterpolator

# Seconds, forward, right, depth change, yaw. Sweep each long aisle looking inward.
KNOTS = np.array([
    (0,0,0,0,0),
    (23,2.09,0,-.18,0),
    (35,2.61,1.24,-.18,-.7854),
    (45,3.85,1.76,-.12,-1.5708),
    (55,5.09,1.24,-.06,-2.3562),
    (65,5.61,0,0,-3.14159),
    (75,5.09,-1.24,.06,-3.92699),
    (85,3.85,-1.76,.12,-4.71239),
    (95,2.61,-1.24,.18,-5.49779),
    (107,2.09,0,.22,-2*np.pi),
    (119,.41,-.34,.77,-2*np.pi+.06),
    (133,-.56,-2.05,1.23,-2*np.pi+.55),
    (145,-.51,-3.78,1.39,-2*np.pi+.82),
    (155,.55,-4.80,1.23,-2*np.pi+.97),
    *[(121+t,x,y,z,yaw-2*np.pi) for t,x,y,z,yaw in (
    (46,2.4,-4.94,1.0,1.59),
    (59,4.65,-4.57,.72,2.17),
    (70,5.63,-3.14,.30,2.16),
    (80,6.42,-1.94,.15,2.53),
    (94,7.72,-1.40,.32,1.33),
    (105,8.34,-.80,.38,.37),
    (114,8.54,.25,.18,-.14),
    (121,8.55,.65,.18,.24),
    (135,8.45,.78,.37,1.62),
    (146,8.32,1.65,.75,2.72),
    (155,8.18,3.05,.84,3.36),
    (167,7.95,5.15,1.24,4.11),
    (179,9.45,5.98,1.88,4.65),
    (186,9.75,6.02,1.95,5.15),
    (198,8.45,6.0,1.98,4.65),
    (213,5.63,6.05,1.89,4.64),
    (229,2.55,5.94,1.92,4.72),
    (244,-.24,5.98,1.98,4.79),
    (253,-1.03,5.38,1.65,5.43),
    (268,-1.65,2.95,1.75,5.58),
    (284,-1.88,.42,1.92,6.11),
    (291,-1.88,.42,1.92,6.11),
    )],
])
SECONDS = int(KNOTS[-1,0])
CURVE = PchipInterpolator(KNOTS[:,0], KNOTS[:,1:], axis=0)


def reference(anchor,elapsed):
    x,y,z,yaw = CURVE(np.clip(elapsed,0,SECONDS))
    c,s=cos(anchor[3]),sin(anchor[3])
    return np.asarray(anchor)+[c*x-s*y,s*x+c*y,z,yaw]


def corridor(anchor,pose,*,min_depth_offset=-.55):
    dx,dy,dz=np.asarray(pose[:3])-anchor[:3]
    c,s=cos(anchor[3]),sin(anchor[3])
    x,y=c*dx+s*dy,-s*dx+c*dy
    def box(cx,cy,a,b):
        return np.hypot(max(0.,abs(x-cx)-a),max(0.,abs(y-cy)-b))
    return (-2.65<=x<=10.3 and -5.7<=y<=6.8 and min_depth_offset<=dz<=2.31
            and np.hypot(x-3.85,y)>=1.42 and np.hypot(x-6.15,y-2.5)>=1.1
            and box(2.15,-2.6,.55,.55)>=.55 and box(10.65,0,.3,.75)>=.65
            and np.hypot(y-3.6,dz-2.8)>=.95
            and np.hypot(x-7.95,y+8)>=1.)
