"""Sensor-only eligibility shared by live B0 and timestamp replay."""
from bisect import bisect_right
import numpy as np
from local_passage import CORNER_NS
from rolling_motion import stopping_m, SPEED_MPS, world_xy, admissible_motion, BRAKE_DECEL_MPS2, DRIVE_ACCEL_MPS2, REACTION_S

# Bound vertical travel at constant velocity over command + reaction + braking.
HORIZON_S=.25+REACTION_S+(SPEED_MPS+DRIVE_ACCEL_MPS2*REACTION_S)/BRAKE_DECEL_MPS2


def guard(streams,tick,yaw):
    recent={}
    for k,rows in streams.items():
        i=bisect_right(rows,tick,key=lambda row:row[0])-1
        if i<0 or tick-rows[i][0]>CORNER_NS:
            return 'stale_'+k,None
        recent[k]=rows[i][1]
    vel=recent.pop('vel')
    gyro=recent.pop('gyro')
    drift=world_xy(yaw,vel[:2])
    if any(r is not None and r<=stopping_m(SPEED_MPS)+.49 for r in recent.values()):
        return 'corner',None
    if np.linalg.norm(drift)>SPEED_MPS or not admissible_motion(vel[3:],vel[:3]+gyro):
        return 'motion',None
    if abs(vel[2])*HORIZON_S>.035:
        return 'vertical',None
    return 'eligible',drift
