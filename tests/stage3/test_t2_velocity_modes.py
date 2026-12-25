from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_velocity_modes import axis, profile_solver, velocity_mode


def test_velocity_modes_use_time_weighted_training_rows_only():
    q = Rotation.from_euler('z', .35).as_matrix()[:2, :2]
    just_normals = np.array([[1., 0.], [1., 0.], [0., 1.], [0., 1.]])@q.T
    separation = np.array([1., -1., .5, -.24])
    projected = velocity_mode(just_normals*separation[:, None], separation, 1., .25)
    assert projected['matches'] == 4 and projected['support'] == 3
    assert np.isclose(projected['ratio'], .5/np.sqrt(2))
    assert np.isclose(projected['unweighted_normals_ratio'], 1.)
    assert np.allclose(projected['weak_body_fr'], axis(q[:, 1]))
    assert np.allclose(projected['strong_body_fr'], axis(q[:, 0]))


def test_too_few_independent_time_samples_has_no_direction():
    result = velocity_mode(np.eye(2), [1., 1.], 1., .25)
    assert result['support'] == 2 and result['ratio'] == 0.
    assert result['weak_body_fr'] is None


def test_profiling_a_rejected_fit_keeps_its_verdict_and_uses_its_exact_rows():
    timed = np.array([[1., 0.], [1., 0.], [0., .15], [0., -.15]])
    intervals = np.ones(4)
    rejected = dict(status='rejected', reason='velocity_rank_or_temporal_leverage',
                    gate_reasons=['velocity_rank_or_temporal_leverage'],
                    velocity_rank_ratio_by_direction=[.15,.15], score_m=.014)
    original = lambda *args, **kwargs: rejected
    fit = SimpleNamespace(validate=original, clouds=lambda *args: [1, 2],
                          held_mask=lambda bins: bins, compare=lambda *args: (None,timed,intervals),
                          POLICY=dict(minimum_temporal_leverage_fraction=.25),
                          R=dict(correspondence_gate_m=[.16], minimum_normal_svd_ratio=.22))
    solver = lambda data, dt, _yaw, surfels: fit.validate(data, [0.,.2], dt, surfels)
    audited = profile_solver(fit, solver, None, 1., 0., surfels=None)
    assert fit.validate is original
    assert audited['status'] == 'rejected'
    assert audited['reason'] == rejected['reason']
    assert audited['velocity_mode_audit'][1]['weak_body_fr'] == [0.,1.]
