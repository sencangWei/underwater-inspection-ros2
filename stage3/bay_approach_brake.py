"""Optional longitudinal speed shaping for the scripted B0 map entrance."""

from math import cos, isfinite, sin, sqrt

import numpy as np

from pipe_functional_bay import BAY_OBSERVED_START_KNOTS, BAY_SECONDS


# Lower than the observed 0.0268 m/s² between the final two #96 audit
# samples. This is an approach tuning seed, not a certified deceleration.
NOMINAL_DECEL_MPS2 = .025
RESPONSE_BUDGET_S = .25


def approach_speed(remaining_m):
    """Solve d = v*t + v²/(2*a) for the scripted station distance."""
    if remaining_m <= 0. or not isfinite(remaining_m):
        return 0.
    at = NOMINAL_DECEL_MPS2*RESPONSE_BUDGET_S
    two_ad = 2.*NOMINAL_DECEL_MPS2*remaining_m
    return two_ad/(sqrt(at*at+two_ad)+at)


def bounded_forward_wrench(tau, anchor, pose, body_velocity, damping, force_limit):
    """Limit only forward thrust along the survey axis using admitted state."""
    offset = np.asarray(pose[:2])-anchor[:2]
    heading = anchor[3]
    remaining = BAY_OBSERVED_START_KNOTS[-1,1]-np.dot(offset,(cos(heading),sin(heading)))
    body_axis = np.array([cos(heading-pose[5]),sin(heading-pose[5])])
    speed = float(body_axis @ body_velocity[:2])
    cap = approach_speed(remaining)
    nominal = float(body_axis @ tau[:2])
    bound = float(np.clip(damping*(cap-speed),-force_limit,force_limit))
    applied = min(nominal,bound)
    # Preserve torque/depth and the separately regulated lateral component.
    tau[:2] += (applied-nominal)*body_axis
    tau[:2] = np.clip(tau[:2],-force_limit,force_limit)
    return dict(remaining_m=float(remaining),speed_mps=speed,speed_cap_mps=cap,
                forward_nominal_n=nominal,forward_applied_n=float(body_axis@tau[:2]))


def attach_approach_brake(pilot):
    controller = pilot.position
    original = controller.compute_control
    last_log = None

    def shaped(target, pose, velocity, dt):
        nonlocal last_log
        # The guard owns the scripted entrance only. The certified tracker
        # reuses this PID but must cross the former survey end station.
        if pilot.finished is not None:
            return original(target,pose,velocity,dt)
        elapsed = (pilot.tick-pilot.started-pilot.paused_ns)/1e9
        if elapsed < BAY_SECONDS:
            return original(target,pose,velocity,dt)

        # The stock integral accumulates the position error while the speed
        # limiter is active. Remove only its travel-axis component, to avoid
        # reapplying that stored thrust during the final approach.
        heading_error = pilot.anchor[3]-pose[5]
        direction = np.array([cos(heading_error),sin(heading_error)])
        controller.integral[:2] -= (direction@controller.integral[:2])*direction
        tau, debug = original(target,pose,velocity,dt)
        controller.integral[:2] -= (direction@controller.integral[:2])*direction
        data = bounded_forward_wrench(tau,pilot.anchor,pose,velocity,controller.Kd[0,0],controller.max_force)
        if last_log is None or pilot.tick-last_log>=250_000_000:
            pilot.report('survey_approach_brake',**data)
            last_log = pilot.tick
        return tau,debug

    controller.compute_control = shaped
