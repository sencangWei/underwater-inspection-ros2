"""Low-speed, zero-current Stonefish settings shared by planner and pilot."""

import math

import numpy as np


SPEED_MPS = .05
MAX_SPEED_MPS = .06
STEP_M = .10
REACTION_S = .60
BRAKE_DECEL_MPS2 = .025
DRIVE_LIMIT_N = 2.5
DRIVE_ACCEL_MPS2 = .041  # 2.5 N / the fitted lower horizontal effective mass (62 kg).
MAX_TILT_RAD = .10
MAX_YAW_RATE_RAD_S = .04
MODE = 'b0_swept_fixed_depth_v1'


def world_xy(yaw, body_xy):
    c,s = math.cos(yaw),math.sin(yaw)
    return np.asarray(((c,-s),(s,c)))@body_xy


def admissible_motion(attitude, velocity):
    return (len(attitude)==3 and len(velocity)==6 and all(map(math.isfinite,(*attitude,*velocity)))
            and max(abs(attitude[0]),abs(attitude[1]))<=MAX_TILT_RAD
            and math.hypot(*velocity[:2])<=MAX_SPEED_MPS
            and abs(velocity[5])<=MAX_YAW_RATE_RAD_S)


def stopping_m(speed):
    end_speed=speed+DRIVE_ACCEL_MPS2*REACTION_S
    return (speed*REACTION_S+.5*DRIVE_ACCEL_MPS2*REACTION_S**2
            +end_speed**2/(2*BRAKE_DECEL_MPS2))


def velocity_wrench(yaw, body_xy, displacement_ne, *, brake=False):
    """Positive damping without PID state, using the existing 7 N XY ceiling."""
    body_xy=np.asarray(body_xy)
    if brake:
        desired=np.zeros(2)
    else:
        delta=world_xy(-yaw,displacement_ne)
        distance=np.linalg.norm(delta)
        desired=delta*min(1.,SPEED_MPS/max(distance,1e-12))
    wrench=80.*(desired-body_xy)
    limit=7. if brake else DRIVE_LIMIT_N
    return wrench*min(1.,limit/max(np.linalg.norm(wrench),1e-12))


__all__ = ["SPEED_MPS", "MAX_SPEED_MPS", "STEP_M", "REACTION_S", "BRAKE_DECEL_MPS2", "DRIVE_LIMIT_N", "DRIVE_ACCEL_MPS2", "MAX_TILT_RAD", "MAX_YAW_RATE_RAD_S", "MODE", "world_xy", "admissible_motion", "stopping_m", "velocity_wrench"]
