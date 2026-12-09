"""Diagnostic directions from the exact two registration Jacobians, no new acceptance rules."""

import numpy as np


def axis(vector):
    value = np.asarray(vector, dtype=float)
    return value if value[np.argmax(abs(value))] >= 0 else -value


def velocity_mode(jacobian, intervals, dt, minimum_fraction):
    jacobian, intervals = np.asarray(jacobian), np.asarray(intervals)
    timed = abs(intervals) >= minimum_fraction*dt
    J = jacobian[timed]
    nonzero = abs(intervals) > 1e-12
    # The unweighted normal direction is a diagnostic, not the velocity gate.
    normals = jacobian[nonzero]/intervals[nonzero, None]
    plain = np.linalg.svd(normals, compute_uv=False) if len(normals) >= 2 else []
    counts = dict(matches=len(intervals), support=len(J), minimum_separation_s=float(minimum_fraction*dt),
                  unweighted_normals_ratio=(float(plain[1]/plain[0]) if len(plain) and plain[0] > 0 else None))
    if len(J) < 3:
        return dict(counts, ratio=0., weak_body_fr=None, strong_body_fr=None)
    _, singular, right = np.linalg.svd(J, full_matrices=False)
    if singular[0] <= 0:
        return dict(counts, ratio=0., weak_body_fr=None, strong_body_fr=None)
    # With nearly identical singular values the axes are not distinctive.
    weak = axis(right[1]).tolist() if singular[1] < singular[0] else None
    strong = axis(right[0]).tolist() if weak is not None else None
    return dict(counts, ratio=float(singular[1]/singular[0]),
                singular_values=singular.tolist(), weak_body_fr=weak, strong_body_fr=strong)


def profile_solver(fit, solver, data, dt, yaw, **kwargs):
    """Capture the same linearization as the verdict without altering that verdict."""
    original = fit.validate
    visits = []

    def collect(data, velocity, dt, surfels, **options):
        record = original(data, velocity, dt, surfels, **options)
        visits.append((record, np.asarray(velocity).copy()))
        return record

    fit.validate = collect
    try:
        result = solver(data, dt, yaw, **kwargs)
    finally:
        fit.validate = original
    chosen = result.get("damping_fit", result)
    ratios = chosen.get("velocity_rank_ratio_by_direction")
    if ratios is None:
        return result
    key = ("velocity_rank_ratio_by_direction", "gate_reasons", "score_m")
    available = [velocity for verdict, velocity in visits if all(verdict.get(k) == chosen.get(k) for k in key)]
    if not available:
        raise ValueError("cannot reconstruct the selected velocity linearization")
    v = chosen.get("local_reference_velocity_mps", available[0])
    train = fit.clouds(data, v, lambda bins: ~fit.held_mask(bins), kwargs["surfels"])
    gate = fit.R["correspondence_gate_m"][-1]
    fraction = fit.POLICY["minimum_temporal_leverage_fraction"]
    modes = [velocity_mode(*fit.compare(*train[::direction], gate)[1:], dt, fraction)
             for direction in (1, -1)]
    if not np.allclose([row["ratio"] for row in modes], ratios, atol=1e-12, rtol=1e-10):
        raise ValueError("recorded rank ratios differ from the reported fit")
    return dict(result, velocity_mode_audit=modes, velocity_rank_floor=fit.R["minimum_normal_svd_ratio"])
