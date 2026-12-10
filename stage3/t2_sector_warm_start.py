"""Causal search initialisation for the offline T2 sector comparison."""

import numpy as np


NO_FIT = "no_bounded_converged_velocity_fit"


def transported_seed(previous, reference_ns, clock_ns, imu_prefix, transport, max_age_ns):
    if previous is None:
        return None, "no_previous_accepted_pair"
    earlier = previous["reference_ns"]
    if not (earlier < reference_ns and previous["decision_clock_ns"] <= clock_ns
            and 0 <= reference_ns-previous["moving_ns"] <= max_age_ns):
        return None, "previous_motion_stale_or_not_causal"
    try:
        old_frame, _ = transport([earlier, reference_ns], earlier, imu_prefix)
        new_frame, _ = transport([earlier, reference_ns], reference_ns, imu_prefix)
        change = new_frame[0] * old_frame[0].inv()
        v = change.apply([*previous["local_reference_velocity_mps"], 0.])[:2]
    except (IndexError, ValueError):
        return None, "no_continuous_imu_bracket"
    if not np.isfinite(v).all():
        return None, "invalid_transported_velocity"
    return v, None


def retry(fit, seed, skip_reason, data, dt, yaw, *, surfels, imu_rotation_point_bound_m=None):
    args = dict(surfels=surfels, imu_rotation_point_bound_m=imu_rotation_point_bound_m)
    base = fit.fit(data, dt, yaw, **args)
    if base.get("reason") != NO_FIT:
        return base  # Do not override a frozen holdout, geometry, rank or ambiguity decision.
    if seed is None:
        return dict(base, warm_start_tried=False, warm_start_status=skip_reason)
    limit = fit.POLICY["maximum_horizontal_speed_mps"]
    distance = fit.R["search_maximum_translation_m"]
    if np.linalg.norm(seed) > limit or np.linalg.norm(seed)*dt > distance:
        return dict(base, warm_start_tried=False, warm_start_status="seed_outside_search_domain")
    note = dict(warm_start_tried=True, warm_start_seed_mps=seed.tolist())
    v = fit.iterate(data, seed, dt, surfels)
    if v is None:
        return dict(base, **note, warm_start_status="did_not_converge")
    quality = fit.validate(data, v, dt, **args)
    if quality["gate_reasons"]:
        return dict(base, **note, warm_start_status=";".join(quality["gate_reasons"]),
                    warm_start_validation=quality)
    return dict(quality, **note, warm_start_status="accepted", converged_seeds=1, accepted_seeds=1,
                status="accepted", reason=None, local_reference_velocity_mps=v.tolist(),
                T_reference_moving=dict(x_m=float(v[0]*dt), y_m=float(v[1]*dt), yaw_rad=yaw),
                uncertainty_calibrated=False)


def damped_iterate(fit, data, initial, dt, surfels):
    """Under-relax reversing ICP steps without relaxing the convergence criterion."""
    v = np.asarray(initial, dtype=float)
    for gate in fit.R["correspondence_gate_m"]:
        previous_step = None
        for _ in range(fit.R["maximum_iterations_per_gate"]):
            train = fit.clouds(data, v, lambda bins: ~fit.held_mask(bins), surfels)
            first, second = (fit.compare(*train[::direction], gate) for direction in (1, -1))
            if min(len(first[0]), len(second[0])) < 3:
                return None
            errors = np.r_[first[0], second[0]]
            jacobian = np.vstack([first[1], second[1]])
            w = np.sqrt(np.minimum(1, fit.R["huber_transition_m"]/np.maximum(abs(errors), 1e-12)))
            step, _, rank, _ = np.linalg.lstsq(w[:, None]*jacobian, -w*errors, rcond=1e-7)
            unscaled_motion = np.linalg.norm(step)*dt
            scale = .5 if previous_step is not None and step@previous_step < 0 else 1.
            candidate = v + scale*step
            if (rank < 2 or np.linalg.norm(candidate) > fit.POLICY["maximum_horizontal_speed_mps"]
                    or np.linalg.norm(candidate)*dt > fit.R["search_maximum_translation_m"]):
                return None
            v = candidate
            if unscaled_motion <= fit.POLICY["convergence_translation_m"]:
                break
            previous_step = step
        else:
            return None
    return v


def damping_retry(fit, base, data, dt, yaw, **args):
    if base.get("reason") != NO_FIT:
        return base
    # The same frozen multi-start code reruns all holdout, rank and ambiguity
    # checks. This swap is restricted to the serial fixture-only evaluator.
    original = fit.iterate
    fit.iterate = lambda data, seed, spacing, surfels: damped_iterate(fit, data, seed, spacing, surfels)
    try:
        result = fit.fit(data, dt, yaw, **args)
    finally:
        fit.iterate = original
    if result["status"] != "accepted":
        return dict(base, damping_status=result["reason"], damping_fit=result)
    return dict(result, damping_status="accepted")


def backtracking_iterate(fit, data, initial, dt, surfels):
    """Reevaluate the robust training cost after each bounded ICP trial step."""
    v = np.asarray(initial,dtype=float)
    transition = fit.R["huber_transition_m"]

    def huber(e):
        e = abs(e)
        return np.where(e<=transition,.5*e**2,transition*(e-.5*transition))

    counts = sum(int(np.count_nonzero(~fit.held_mask(indices))) for _,indices,_ in data)

    def evaluate(velocity,gate):
        train = fit.clouds(data,velocity,lambda bins: ~fit.held_mask(bins),surfels)
        first, second = (fit.compare(*train[::direction],gate) for direction in (1,-1))
        if min(len(first[0]),len(second[0]))<3:
            return None
        errors = np.r_[first[0],second[0]]
        jacobian = np.vstack((first[1],second[1]))
        # Missing correspondences must not make a trial step look better by
        # shrinking its training population.
        objective = float(huber(errors).sum()+(counts-len(errors))*huber(gate))
        return objective,errors,jacobian

    for gate in fit.R["correspondence_gate_m"]:
        current = evaluate(v,gate)
        if current is None:
            return None
        for _ in range(fit.R["maximum_iterations_per_gate"]):
            cost,errors,jacobian = current
            weight = np.sqrt(np.minimum(1,transition/np.maximum(abs(errors),1e-12)))
            step,_,rank,_ = np.linalg.lstsq(weight[:,None]*jacobian,-weight*errors,rcond=1e-7)
            if rank < 2:
                return None
            if np.linalg.norm(step)*dt <= fit.POLICY["convergence_translation_m"]:
                # Same full, unscaled step is required to establish convergence.
                candidate = v+step
                if in_bounds(fit,candidate,dt):
                    v = candidate
                    break
                return None
            for scale in (1.,.5,.25,.125):
                candidate = v+scale*step
                if not in_bounds(fit,candidate,dt):
                    continue
                reduced = evaluate(candidate,gate)
                if reduced is not None and reduced[0]<cost:
                    v,current = candidate,reduced
                    break
            else:
                return None
        else:
            return None
    return v


def in_bounds(fit, velocity, dt):
    speed = np.linalg.norm(velocity)
    return (speed<=fit.POLICY["maximum_horizontal_speed_mps"]
            and speed*dt<=fit.R["search_maximum_translation_m"])


def backtracking_retry(fit, base, data, dt, yaw, **args):
    if base.get("reason") != NO_FIT:
        return base
    # Retry only no-solution exits. Original multi-start, final validation,
    # held-out, ambiguity and speed gates still run unchanged.
    original = fit.iterate
    fit.iterate = lambda data, seed, spacing, surfels: backtracking_iterate(fit,data,seed,spacing,surfels)
    try:
        result = fit.fit(data,dt,yaw,**args)
    finally:
        fit.iterate = original
    if result["status"] != "accepted":
        return dict(base,backtracking_status=result["reason"],backtracking_fit=result)
    return dict(result,backtracking_status="accepted")
