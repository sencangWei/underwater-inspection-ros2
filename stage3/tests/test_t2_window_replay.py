from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_t2_window_replay import huber_proof_errors, node_decisions


def test_post_factor_records_native_pre_and_post_fit_with_cutoff():
    fields = ('reference_ns=10 moving_ns=20 available_ns=30 frame_ns=40 '
              'ref_lo_ns=8 ref_hi_ns=12 dx_m=0.1 dy_m=0.2 sigma_m=0.08 '
              'huber_cutoff_sigma=3 pre_predicted_x_m=0.1 pre_predicted_y_m=0.4')
    trace = (f'[STAGE2_RELATIVE_XY_FACTOR] {fields}\n'
             f'[STAGE2_RELATIVE_XY_POST] {fields} predicted_x_m=0.1 predicted_y_m=0.3')
    rows = node_decisions(trace, ['10 20 30 5 30 0.1 0.2'], 1, 40)
    assert np.isclose(rows[0]['pre_fit_error_m'], .2)
    assert np.isclose(rows[0]['post_fit_error_m'], .1)
    assert huber_proof_errors(rows, 3) == []
    assert huber_proof_errors(rows, 1)


def test_factor_with_future_availability_or_missing_fit_does_not_pass():
    row = dict(decision='FACTOR', huber_delta_sigma=3, sigma_m=.08,
               pre_fit_error_m=.2, post_fit_error_m=.1,
               reference_ns=10, moving_ns=20, available_ns=30, frame_ns=29)
    assert huber_proof_errors([row], 3) == ['candidate had a noncausal factor attachment']
    assert huber_proof_errors([{**row, 'post_fit_error_m': None}], 3)
    assert huber_proof_errors([], 3)
