"""Empirical drift-aware calibration for the SVIn2 local pose covariance.

The native square-root marginal covariance describes local visual-inertial
uncertainty but not accumulated pose drift.  Offline NEES checks on two B0
wide-survey runs showed severe overconfidence: 2-D horizontal NEES mean about
586-2239 (ideal 2) and 95% chi-square coverage 4-5% (ideal 95%).  This module
adds a conservative base/yaw scale and a time-growing drift term calibrated on
those runs.  It is a diagnostic calibration, not a sensor model; re-calibrate
when the estimator build, route length, or scene changes.

Calibration parameters (2026-12-21, B0 Echo/Omniscan A/B, 231-239 s):
  horizontal: 1.0 * native + (0.75 mm/s * elapsed)^2 * I
  yaw:        500.0 * native + (1.0e-5 rad/s * elapsed)^2
The chosen terms give mean horizontal NEES 0.82-1.96 and 95% coverage ~100%
on the two calibration runs; yaw NEES 1.27-1.36 with 95-97% coverage.
"""

from math import isfinite
import numpy as np

XY_BASE_SCALE = 1.0
YAW_BASE_SCALE = 500.0
XY_DRIFT_STD_PER_S = 7.5e-4   # m/s, one-sigma per horizontal axis
YAW_DRIFT_STD_PER_S = 1.0e-5  # rad/s

METADATA = dict(
    horizontal_base_scale=XY_BASE_SCALE,
    horizontal_drift_std_per_s_m=XY_DRIFT_STD_PER_S,
    yaw_base_scale=YAW_BASE_SCALE,
    yaw_drift_std_per_s_rad=YAW_DRIFT_STD_PER_S,
    calibration_runs=('B0_live_opti_echo_sonar_ab_on_04', 'B0_live_opti_echo_sonar_ab_off_01'),
    note='Diagnostic drift-aware inflation of local SVIn2 covariance; not a sensor model',
)


def _elapsed(elapsed_s):
    if not isfinite(elapsed_s):
        raise ValueError('elapsed time must be finite')
    return max(0., float(elapsed_s))


def calibrate_pose_covariance(cov, elapsed_s):
    """Return a drift-aware calibrated 6x6 (or flattened 36) pose covariance.

    Axes follow ROS pose covariance: x, y, z, roll, pitch, yaw.  The horizontal
    xy block and yaw are scaled by the same diagonal transform so cross terms
    remain positive semidefinite; an isotropic drift variance is then added to
    x, y, and yaw.
    """
    a = np.asarray(cov, dtype=float)
    flat = a.shape == (36,)
    if flat:
        a = a.reshape(6, 6)
    if a.shape != (6, 6) or not np.isfinite(a).all():
        raise ValueError('expected a finite 6x6 covariance')
    t = _elapsed(elapsed_s)
    scale = np.ones(6)
    scale[0] = scale[1] = np.sqrt(XY_BASE_SCALE)
    scale[5] = np.sqrt(YAW_BASE_SCALE)
    out = scale[:, None] * a * scale[None, :]
    drift_xy = (XY_DRIFT_STD_PER_S * t) ** 2
    out[0, 0] += drift_xy
    out[1, 1] += drift_xy
    out[5, 5] += (YAW_DRIFT_STD_PER_S * t) ** 2
    out = 0.5 * (out + out.T)
    return out.ravel() if flat else out


def calibrate_horizontal_covariance(cov, elapsed_s):
    """Calibrate a 3x3 x/y/yaw horizontal covariance block."""
    a = np.asarray(cov, dtype=float)
    if a.shape != (3, 3) or not np.isfinite(a).all():
        raise ValueError('expected a finite 3x3 horizontal covariance')
    t = _elapsed(elapsed_s)
    scale = np.array([np.sqrt(XY_BASE_SCALE), np.sqrt(XY_BASE_SCALE), np.sqrt(YAW_BASE_SCALE)])
    out = scale[:, None] * a * scale[None, :]
    out[0, 0] += (XY_DRIFT_STD_PER_S * t) ** 2
    out[1, 1] += (XY_DRIFT_STD_PER_S * t) ** 2
    out[2, 2] += (YAW_DRIFT_STD_PER_S * t) ** 2
    return 0.5 * (out + out.T)
