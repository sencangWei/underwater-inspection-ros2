from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from t2_sector_warm_start import damped_iterate, retry, transported_seed


def test_causal_seed_rejects_late_or_stale_prior_and_transports_heading():
    previous = dict(reference_ns=10, moving_ns=20, decision_clock_ns=23,
                    local_reference_velocity_mps=[.2, 0.])

    def transport(_points, anchor, _imu):
        return [Rotation.from_euler('z', 0. if anchor == 10 else -np.pi/2)], 0

    seed, reason = transported_seed(previous, 25, 28, [], transport, 10)
    assert reason is None
    assert np.allclose(seed, [0., -.2])
    for reference, clock in ((25, 22), (31, 35)):
        no_seed, reason = transported_seed(previous, reference, clock, [], transport, 10)
        assert no_seed is None and reason == 'previous_motion_stale_or_not_causal'


def test_warm_retry_never_overrides_rank_rejection():
    verdict = dict(status='rejected', reason='velocity_rank_or_temporal_leverage')
    fitter = SimpleNamespace(fit=lambda *args, **kwargs: verdict)
    result = retry(fitter, np.zeros(2), None, [], 1., 0., surfels=None)
    assert result is verdict


def test_damping_breaks_two_cycle_without_faking_step_convergence():
    rows = np.tile(np.eye(2), (2, 1))
    fitter = SimpleNamespace(
        R=dict(correspondence_gate_m=[.2], maximum_iterations_per_gate=3,
               huber_transition_m=.1, search_maximum_translation_m=1.),
        POLICY=dict(maximum_horizontal_speed_mps=.5, convergence_translation_m=.001),
        clouds=lambda _data, v, _retain, _surfels: (v, v),
        compare=lambda a, _b, _gate: (2*rows@a, rows),
    )
    assert np.allclose(damped_iterate(fitter, [], [.1, .05], 1., None), [0., 0.])
    fitter.R['maximum_iterations_per_gate'] = 2
    assert damped_iterate(fitter, [], [.1, .05], 1., None) is None
