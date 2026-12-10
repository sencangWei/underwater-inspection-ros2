"""Use the measured slab for short fixed-depth advances, not full-route permission."""

from math import atan2, cos, hypot, pi, sin
from types import SimpleNamespace

import numpy as np

from rolling_motion import MAX_SPEED_MPS, STEP_M, admissible_motion, stopping_m, world_xy
from swept_clearance import SweptClearance
from volume_planner import UNKNOWN


class RollingFlat:
    def __init__(self, volume, cells, world, local, depth, route=()):
        # Explicit UNKNOWN border for the robot's current footprint near the
        # native map edge. Unknown addresses are never converted to free.
        border = int(np.ceil(1.1/volume.step))
        grid = np.pad(cells,border,constant_values=UNKNOWN)
        lattice = SimpleNamespace(origin=volume.origin[:2]-border*volume.step,step=volume.step,
                                  voxels=grid)
        self.swept=SweptClearance(lattice,grid)
        self.world,self.local,self.depth=world,local,depth
        self.route=route

    def map_xy(self, p):
        return np.asarray(self.world((*p[:2],self.depth)))[:2]

    def motion_result(self, pos, attitude, velocity, direction, distance):
        yaw=attitude[2]
        start=np.asarray(pos[:2])
        v=world_xy(yaw,velocity[:2])
        speed=hypot(*v)
        drift=v*stopping_m(speed)/speed if speed>1e-9 else np.zeros(2)
        map_start=self.map_xy(start)
        offset=self.map_xy(start+np.array([cos(yaw),sin(yaw)]))-map_start
        map_yaw=atan2(offset[1],offset[0])
        toward=direction*(distance+stopping_m(MAX_SPEED_MPS)) if distance>0. else np.zeros(2)
        # Also check the extreme where existing motion drifts off the path
        # before new thrust takes effect, then the new direction brakes.
        # The path list includes the direct braking corridor as well.
        points=(start+toward,start+drift,start+drift+toward)
        return self.swept.check(map_start,map_yaw,[(*self.map_xy(p),map_yaw) for p in points],
                                convex_envelope=True)

    def step(self, pos, attitude, velocity, goal):
        if not admissible_motion(attitude,velocity):
            return None,'motion_outside_envelope',None
        here=np.asarray(pos[:2])
        delta=np.asarray(goal[:2])-here
        gap=hypot(*delta)
        if gap<.065:
            check=self.motion_result(pos,attitude,velocity,np.zeros(2),0.)
            return ((*here,pos[2]),'goal_stop',check) if check.allowed else (None,check.reason,check)
        directions=[]
        if self.route:
            closest=min(range(len(self.route)),key=lambda i: np.linalg.norm(self.route[i][:2]-here))
            for next_point in self.route[closest:]:
                offset=next_point[:2]-here
                if np.linalg.norm(offset)>=.07:
                    directions.append((atan2(offset[1],offset[0]),'nav2_short_segment'))
                    break
        angle=atan2(delta[1],delta[0])
        directions.extend((angle+mult*pi/8,'local_observed_step') for mult in (0,1,-1,2,-2,3,-3,4,-4))
        first_reject=None
        for yaw,source in directions:
            direction=np.array([cos(yaw),sin(yaw)])
            distance=min(STEP_M,gap)
            check=self.motion_result(pos,attitude,velocity,direction,distance)
            if check.allowed:
                return ((*tuple(here+direction*distance),pos[2]),source,check)
            if first_reject is None:
                first_reject=check
        return None,first_reject.reason,first_reject
