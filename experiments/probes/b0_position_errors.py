"""Common B0 localization scores. Input is a full set of time-matched XYZ errors in cm."""
import numpy as np


def position_errors(errors_cm):
    """Report horizontal distance and absolute depth error separately."""
    e = np.asarray(errors_cm, dtype=float)
    if e.ndim != 2 or e.shape[1] != 3 or not len(e) or not np.isfinite(e).all():
        raise ValueError("expected a nonempty finite N x 3 array of position errors")

    def summarize(v):
        return dict(n=len(v), mean=float(v.mean()), p95=float(np.percentile(v, 95)),
                    peak=float(v.max()), rmse=float(np.sqrt(np.mean(v*v))), last=float(v[-1]))

    return dict(xy_cm=summarize(np.hypot(e[:, 0], e[:, 1])),
                depth_cm=summarize(np.abs(e[:, 2])))
