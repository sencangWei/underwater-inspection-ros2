"""B0 targeted vertical-fan coverage experiment, local forward/right/down axes."""
from math import cos, sin, pi
import numpy as np
from scipy.interpolate import PchipInterpolator
from site_survey_reference import corridor as site_corridor

# Orient the fan across the previously unseen crate face. At each pier scan
# three bands. Stay above the pipe on the low pass.
KNOTS=[(0,0,0,0,0),(21,2.07,0,-.25,0),(35,2.07,0,-.40,-1.07),
       (50,2.07,0,-.40,-2.04),(61,2.07,0,.86,-2.04),
       (76,2.07,0,.86,-1.07),(90,2.11,0,.03,0),(105,2.11,0,-1.53,0)]


def orbit(start,x,y,radius,yaw,depth,turns=1):
    for i in range(1,int(turns*24)+1):
        a=yaw-2*pi*i/24
        KNOTS.append((start+3.25*i,x-radius*cos(a),y-radius*sin(a),depth,a))


orbit(105,3.85,0,1.74,0,-1.53)
KNOTS.append((199,2.11,0,.10,-2*pi))
orbit(199,3.85,0,1.74,-2*pi,.10)
KNOTS.append((293,2.11,0,1.66,-4*pi))
orbit(293,3.85,0,1.74,-4*pi,1.66)
orbit(371,3.85,0,1.74,-6*pi,1.66,.25)
KNOTS.extend([(402,4.12,2.02,1.57,-6*pi-.75),
              (414,4.4,2.5,1.57,-6*pi)])
orbit(414,6.15,2.5,1.75,-6*pi,1.57)
KNOTS.append((508,4.40,2.50,.02,-8*pi))
orbit(508,6.15,2.5,1.75,-8*pi,.02)
KNOTS.append((602,4.40,2.50,-1.53,-10*pi))
orbit(602,6.15,2.5,1.75,-10*pi,-1.53)
KNOTS.append((685,*KNOTS[-1][1:]))
# Return to cruise depth before the pilot releases thrust for the recorder tail.
KNOTS.extend([(701,4.40,2.50,0.,-12*pi),(706,4.40,2.50,0.,-12*pi)])
KNOTS=np.array(KNOTS)
SECONDS=int(KNOTS[-1,0])
GUARDED_END = {'wall': 92, 'orbit': 199, 'full': SECONDS}
CURVE=PchipInterpolator(KNOTS[:,0],KNOTS[:,1:],axis=0)


def reference(anchor,elapsed,*,curve=CURVE):
    x,y,z,yaw=curve(np.clip(elapsed,0,SECONDS))
    c,s=cos(anchor[3]),sin(anchor[3])
    return np.asarray(anchor)+[c*x-s*y,s*x+c*y,z,yaw]


def corridor(anchor,pose):
    return site_corridor(anchor,pose,min_depth_offset=-1.86)


# During the depth change hold the fan on the observed wall. Rejoin the
# original six orbits at 105 s without changing their time windows.
WALL_KNOTS = np.array([
    (0,0,0,0,0),(21,2.07,0,-.25,0),(35,2.07,0,-.40,-1.22),
    (45,2.07,0,-.40,-1.87),(50,2.07,0,-.40,-1.54),
    (61,2.07,0,.86,-1.54),(66,2.07,0,.86,-1.87),
    (76,2.07,0,.86,-1.22),(92,2.11,0,.03,0)])
WALL_CURVE = PchipInterpolator(np.r_[WALL_KNOTS[:,0],KNOTS[7:,0]],
                              np.vstack((WALL_KNOTS[:,1:],KNOTS[7:,1:])),axis=0)


def wall_reference(anchor,elapsed):
    return reference(anchor,elapsed,curve=WALL_CURVE)


# Compact two-band inspection: face each pier, change depth at the seam.
QUICK_LAPS = {'main': {'high':34, 'low':112}, 'side': {'low':210, 'high':288}}
QUICK_PERIOD = 60
QUICK_END = 365
GUARDED_END['quick'] = QUICK_END
GUARDED_END['pier'] = QUICK_LAPS['main']['low'] + QUICK_PERIOD


GUARDED_END['approach'] = 62
GUARDED_END['detour'] = 74
PRESCAN_S=20


def prescan_reference(anchor,elapsed):
    # Pause the advance at the 0.36 m reference. Ramp yaw out and back.
    t=float(np.clip(elapsed-11.,0.,PRESCAN_S))
    target=approach_reference(anchor,min(elapsed-t,47.))
    fraction=float(np.clip(min(t-1.,PRESCAN_S-1.-t)/8.,0.,1.))
    target[3]+=np.deg2rad(24.)*(1.-cos(pi*fraction))*.5
    return target


def approach_reference(anchor, elapsed):
    """B0 fixed-depth approach. Four-second ramps, 49 s cruise, 5 s hold."""
    t = float(np.clip(elapsed, 0., 57.))
    distance = .04 * (t*t/8 if t < 4 else t-2 if t <= 53 else 53-(57-t)**2/8)
    return np.asarray(anchor) + [distance*cos(anchor[3]), distance*sin(anchor[3]), 0., 0.]


def quick_curve():
    knots = [(0,0,0,0,0),(21,2.09,0,-.25,0)]
    for name,x,y,radius,turn in [('main',3.85,0,1.76,0),('side',6.15,2.5,1.73,2)]:
        for i,(level,start) in enumerate(QUICK_LAPS[name].items()):
            depth = -1.52 if level=='high' else .87
            count = 30 if name=='main' and level=='low' else 24
            for step in range(count+1):
                yaw = -2*pi*(turn+i+step/24)
                dt = step*QUICK_PERIOD/24
                if 0 < step < 24:
                    dt += (1-step/12)*.85
                if step>24:
                    dt += .41*(step-24)
                # Bend inward near the crate on the north-west part of the orbit.
                radius_here = radius
                if name == "main":
                    toward_crate = .55*cos(yaw) + .835*sin(yaw)
                    radius_here -= .12*max(0.,toward_crate)**6
                knots.append((start+dt,x-radius_here*cos(yaw),
                              y-radius_here*sin(yaw),depth,yaw))
        if name=='main':
            knots.append((199.5,4.08,2.03,.87,-4*pi-.785))
    knots.extend([(361,4.42,2.5,0.,-8*pi),(QUICK_END,4.42,2.5,0.,-8*pi)])
    a=np.array(knots)
    return PchipInterpolator(a[:,0],a[:,1:],axis=0)


QUICK_CURVE = quick_curve()


def quick_reference(anchor, elapsed):
    return reference(anchor, np.clip(elapsed,0,QUICK_END),curve=QUICK_CURVE)


# Join the proven two-depth main pier pass to the perimeter survey. Use
# continuous unwrapped yaw and enter the second orbit from the panel side.
def area_curve():
    from site_survey_reference import KNOTS as site
    t = QUICK_CURVE.x[QUICK_CURVE.x <= 172]
    prefix = QUICK_CURVE(t)
    # More clearance on the lower pass near the crate. Preserve the quick
    # profile and all keep-outs. Offset towards the pier along the fan axis.
    a = prefix[:, 3]
    inset = .075 * np.maximum(0., .55*np.cos(a)+.835*np.sin(a))**6
    inset[(t<=112) | (t>=172)] = 0.
    prefix[:, :2] += inset[:, None] * np.column_stack((np.cos(a), np.sin(a)))
    knots = np.column_stack((t, prefix)).tolist()
    # Sweep across the inner face from above its lip, then continue west.
    for tick, depth, angle in [(185, -.42, -.87), (195, -1.23, -1.23),
                               (205, -1.23, -1.88), (216, -.4, -1.53),
                               (228, .22, -.65), (238, .22, 0.)]:
        knots.append([tick, 2.09, 0., depth, -4*pi+angle])
    for tick,x,y,z,angle in site:
        if 107 < tick <= 267:
            knots.append([tick+131,x,y,z,angle-2*pi])
    for start, depth, turn in [(410,.87,0),(488,-1.52,1)]:
        for i in range(25):
            a = pi+2*pi*(turn+i/24)
            knots.append([start+2.5*i+((1-i/12)*.85 if 0<i<24 else 0),6.15-1.73*cos(a),2.5-1.73*sin(a),depth,a-4*pi])
    knots.append([568,8.18,3.05,.84,3.36])
    for tick,x,y,z,angle in site:
        if tick > 276:
            if tick == 389:  # hold above the pipe when returning to the pad
                z = 1.35
            knots.append([tick+294,x,y,z,angle+2*pi])
    a = np.asarray(knots)
    return PchipInterpolator(a[:,0], a[:,1:], axis=0)


AREA_CURVE = area_curve()
GUARDED_END['area'] = int(AREA_CURVE.x[-1])
AREA_WINDOWS = [(34,172,'main'), (410,548,'side')]


def area_reference(anchor, elapsed):
    return reference(anchor, np.clip(elapsed,0,GUARDED_END['area']), curve=AREA_CURVE)


# Target the upper *vertical* walls. At 1.90 m depth the downward-looking
# fan overlaps the lower pass without needing a change in vehicle pitch.
# Each long traverse crosses the face nearly normally. Hold depth
# through the far corner, then return to cruise depth.
CRATE_UPPER = np.array([
    (0, 0., 0., 0., 0.),
    (20, 2.09, 0., -.60, 0.),
    (37, 2.09, 0., -.60, -1.18),
    (49, 2.09, 0., -.60, -1.91),
    (61, .87, -.38, -.60, -1.02),
    (73, .02, -1.55, -.60, -.18),
    (91, .02, -3.65, -.60, .18),
    (107, 1.10, -4.76, -.60, pi/2-.18),
    (125, 3.20, -4.76, -.60, pi/2+.18),
    (141, 4.28, -3.65, -.60, pi-.18),
    (159, 4.28, -1.62, -.60, pi+.18),
])
CRATE_CURVE = PchipInterpolator(
    np.r_[CRATE_UPPER[:,0], 167., 172.],
    np.vstack((CRATE_UPPER[:,1:], [[4.28,-1.62,0.,pi+.18]]*2)), axis=0)
GUARDED_END['crate'] = int(CRATE_CURVE.x[-1])


def crate_reference(anchor, elapsed):
    return reference(anchor, np.clip(elapsed,0,GUARDED_END['crate']), curve=CRATE_CURVE)


def perimeter_curve():
    """One sweep per pier for context, four high sidewall views and a raised pipe return."""
    from site_survey_reference import KNOTS as site
    # Same horizontal path and inward bend as the main upper lap.
    t = QUICK_CURVE.x[(QUICK_CURVE.x>=34)&(QUICK_CURVE.x<=94)]
    main = QUICK_CURVE(t)
    knots = [[0,0,0,0,0],[21,2.09,0,-.25,0]]
    knots.extend(np.column_stack((t,main)).tolist())
    for tick,x,y,z,angle in CRATE_UPPER[2:]:
        knots.append([tick+74,x,y,z,angle-2*pi])
    # Join the panel aisle and take a full clockwise pass from its east side.
    for tick,x,y,z,angle in site:
        if 201<=tick<=267:
            knots.append([tick+50,x,y,z,angle])
    for i in range(25):
        angle=-pi+2*pi*i/24
        dt=2.5*i+((1-i/12)*.85 if 0<i<24 else 0)
        knots.append([331+dt,6.15-1.73*cos(angle),2.5-1.73*sin(angle),-.40,angle])
    knots.append([405,8.18,3.05,.62,3.36])
    for tick,x,y,z,angle in site:
        if tick>276:
            # Keep vertical margin through the deceleration at the end of
            # the aisle. The previous deep entry overshot the depth corridor.
            knots.append([tick+132,x,y,min(z,1.35),angle+2*pi])
    knots=np.array(knots)
    return PchipInterpolator(knots[:,0],knots[:,1:],axis=0)


PERIMETER_CURVE = perimeter_curve()
PERIMETER_WINDOWS = [(34,94,'main'), (331,391,'side')]
GUARDED_END['perimeter'] = int(PERIMETER_CURVE.x[-1])


def perimeter_reference(anchor, elapsed):
    return reference(anchor, np.clip(elapsed,0,GUARDED_END['perimeter']), curve=PERIMETER_CURVE)


# Recovery sortie from the normal B0 spawn. Survey the pad and the pipe in
# reverse order so a lost pilot never has to replay both pier orbits.
PIPE_RETURN = np.array([
    (0, 0., 0., 0., 0.),
    (18, -1.80, .35, 1.14, -.14),
    (27, -1.80, .35, 1.35, -.14),
    (43, -1.65, 2.85, 1.16, -.76),
    (59, -1.03, 5.38, 1.15, -.85),
    (68, -.24, 5.98, 1.32, -1.49),
    (84, 2.55, 5.94, 1.34, -1.56),
    (100, 5.63, 6.05, 1.34, -1.64),
    (116, 8.45, 6.0, 1.34, -1.63),
    (126, 9.75, 6.02, 1.34, -1.13),
    (137, 9.45, 5.98, .16, -1.63),
    (144, 9.45, 5.98, .16, -1.63),
])
PIPE_CURVE = PchipInterpolator(PIPE_RETURN[:,0],PIPE_RETURN[:,1:],axis=0)
GUARDED_END['pipe-return'] = int(PIPE_RETURN[-1,0])


def pipe_return_reference(anchor,elapsed):
    return reference(anchor,np.clip(elapsed,0,GUARDED_END['pipe-return']),curve=PIPE_CURVE)
