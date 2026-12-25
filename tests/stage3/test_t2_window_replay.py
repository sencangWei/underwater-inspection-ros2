from pathlib import Path
from hashlib import sha256
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_window_replay import (huber_proof_errors, marginal_environment, node_decisions,
                                  replay_binary_hash, validate_paired_profile)


def test_paired_modes_only_change_three_marginal_switches():
    planar, full = marginal_environment('horizontal'), marginal_environment('full')
    assert planar == marginal_environment(None)
    assert (set(planar)-set(full)) == {'STAGE2_HORIZONTAL_MARGINALS', 'STAGE2_SQRT_TARGET_QR'}
    assert (set(full)-set(planar)) == {'STAGE2_SQUARE_ROOT_COVARIANCE'}
    assert all(planar[k] == full[k] for k in set(planar)&set(full))
    assert marginal_environment('full-target-qr') == {**full, 'STAGE2_SQRT_FULL_TARGET_QR':'1'}


def test_original_hash_gate_and_explicitly_new_replay_baseline(tmp_path):
    binary = tmp_path/'okvis_node'
    binary.write_bytes(b'current native executable')
    actual = sha256(binary.read_bytes()).hexdigest()
    assert replay_binary_hash(binary, actual) == actual
    with pytest.raises(ValueError, match='differs from the capture'):
        replay_binary_hash(binary, 'archived')
    assert replay_binary_hash(binary, 'archived', actual) == actual
    with pytest.raises(ValueError, match='explicitly verified'):
        replay_binary_hash(binary, 'archived', 'wrong')
    with pytest.raises(ValueError, match='explicitly verified'):
        replay_binary_hash(binary, actual, actual)


def test_opt_in_full_qr_acoustic_ab_does_not_relax_other_paired_modes():
    args = dict(mode='full-target-qr',paired_sha='actual',binary='isolated',relative_mode='off',
                sonar_ab=True,mapping_input=False,frozen_config=True,isolated_experiment=False)
    validate_paired_profile(**args)
    validate_paired_profile(**{**args,'relative_mode':'on'})
    for invalid in ({'sonar_ab':False},{'mode':'full'},{'frozen_config':False},
                    {'mapping_input':True},{'isolated_experiment':True},{'binary':None}):
        with pytest.raises(ValueError,match='paired replay|sonar A/B'):
            validate_paired_profile(**{**args,**invalid})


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
