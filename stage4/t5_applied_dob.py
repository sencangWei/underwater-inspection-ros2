"""T5-only measured-thrust adapter for the headless truth control comparison."""

from collections import OrderedDict
from math import atan2, cos, isfinite, sin

import numpy as np

from horizontal_dob import AppliedThrustInterval, HorizontalDOB, HorizontalDOBConfig, HorizontalMotion


TICK_NS = 10_000_000
FILTER_TAU_S = .15
COMPENSATION_LIMIT_N = 45.
MAX_MOTION_AGE_NS = 40_000_000
# Routed truth at 50 Hz sometimes repeats once, then advances five measured
# physics steps. An interval of five steps is causal only if none are missing.
MAX_INTEGRATION_NS = 5*TICK_NS
AGE_NS = 250_000_000
VALID = {'updated', 'unchanged'}


def config_from(dynamics):
    return HorizontalDOBConfig(
        tuple(float(dynamics['mass']+m) for m in dynamics['added_mass_diag'][:2]),
        tuple(map(float,dynamics['linear_damping_diag'][:2])),
        tuple(map(float,dynamics['quad_damping_diag'][:2])),
        FILTER_TAU_S,COMPENSATION_LIMIT_N,AGE_NS,TICK_NS,MAX_INTEGRATION_NS)


class AppliedDOB:
    def __init__(self, config, axes):
        self.axes = np.asarray(axes,dtype=float)
        if self.axes.shape != (8,3) or not np.isfinite(self.axes).all():
            raise ValueError('expected eight finite actuator axes')
        self.filter = HorizontalDOB(config)
        self.force = OrderedDict()
        self.invalidate()

    def invalidate(self):
        self.filter.reset()
        self.force.clear()
        self.motion = self.last_interval = self.qualified_since_ns = None

    def on_force(self, stamp_ns, frame, forces):
        if (type(stamp_ns) is not int or stamp_ns<=0 or frame!='bluerov2'
                or len(forces)!=8 or not all(isfinite(x) for x in forces)):
            self.invalidate()
            return
        sample = tuple(float(x) for x in np.asarray(forces)@self.axes[:,:2])
        if stamp_ns in self.force and self.force[stamp_ns]!=sample:
            self.invalidate()
            return
        self.force[stamp_ns] = sample
        if len(self.force)>64:
            self.force.popitem(last=False)

    def update(self, now_ns, velocity, yaw):
        motion = HorizontalMotion(velocity.stamp_ns,velocity.epoch,tuple(map(float,velocity.ne_mps)),float(yaw))
        if not (0<=now_ns-motion.stamp_ns<=MAX_MOTION_AGE_NS and isfinite(motion.yaw_rad)
                and all(isfinite(x) for x in motion.velocity_ne_mps)):
            self.invalidate()
            return self.filter.observe(now_ns,None)
        old = self.motion
        interval = None
        if old is not None and old.epoch==motion.epoch:
            delta = motion.stamp_ns-old.stamp_ns
            if delta==0 and old==motion:
                interval=self.last_interval
            elif TICK_NS<=delta<=MAX_INTEGRATION_NS and delta%TICK_NS==0:
                samples = [(t,self.force.get(t)) for t in range(old.stamp_ns+TICK_NS,motion.stamp_ns+1,TICK_NS)]
                if all(force is not None for _,force in samples):
                    turn=atan2(sin(motion.yaw_rad-old.yaw_rad),cos(motion.yaw_rad-old.yaw_rad))
                    projected=[rotate(force,old.yaw_rad+turn*(t-old.stamp_ns)/delta) for t,force in samples]
                    mean=tuple(float(x) for x in np.mean(projected,axis=0))
                    interval=AppliedThrustInterval(old.stamp_ns,motion.stamp_ns,motion.epoch,mean)
        self.motion,self.last_interval=motion,interval
        result=self.filter.observe(now_ns,motion,interval)
        if result.status not in VALID:
            self.qualified_since_ns=None
        elif self.qualified_since_ns is None:
            self.qualified_since_ns=motion.stamp_ns
        return result

    def qualified(self, motion_ns):
        return self.qualified_since_ns is not None and motion_ns-self.qualified_since_ns>=AGE_NS


def rotate(force,yaw):
    c,s=cos(yaw),sin(yaw)
    return (c*force[0]-s*force[1],s*force[0]+c*force[1])


def compensated_force(planned, debug, result, qualified, yaw, limit):
    """Replace rather than stack the velocity-loop integral in permitted automatic modes."""
    if (planned.mode not in ('return','hold') or planned.translation_permitted is not True
            or planned.target is None or result.status not in VALID or not qualified):
        return None
    cancellation=rotate(result.cancellation_ne_n,-yaw)
    return np.clip(debug['p_term'][:2]+debug['d_term'][:2]+cancellation,-limit,limit)
