from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_ceres_attribution import audit


def factor_lines(**overrides):
    d = dict(reference_ns=100, moving_ns=160, available_ns=190, frame_ns=210,
             oldest_imu_ns=90, active_imu_count=24, residual_is_in_problem=1, evaluate_ok=1,
             native_evaluate_ok=1, unweighted_error_x_m=.1, unweighted_error_y_m=.2,
             has='1,1,1,1', constant='0,0,0,0', tangent_dim='6,6,6,6',
             jac_xy_norm='0,5.2,1,4', native_xy_norm='0,17,6,12')
    d.update(overrides)
    fields = ' '.join(f'{k}={v}' for k, v in d.items())
    base = f'[STAGE2_RELATIVE_XY_CERES] {fields}'
    return [base+' phase=pre', base+' phase=post good=2 bad=3 termination=0 solve_initial=50 solve_final=48']


DECISIONS = [dict(decision='FACTOR', reference_ns=100, moving_ns=160, frame_ns=210)]


def test_exact_timestamp_zero_weight_does_not_make_an_endpoint_dead():
    result = audit(factor_lines(), DECISIONS)
    assert result['all_live_both_ends']
    assert result['smallest_reference_slack_s'] == 1e-8


def test_frozen_or_stale_or_zero_endpoint_is_not_reported_live():
    for data in (dict(constant='0,1,0,0'), dict(oldest_imu_ns=101), dict(jac_xy_norm='0,0,1,4')):
        assert audit(factor_lines(**data), DECISIONS)['all_live_both_ends'] is False


def test_missing_post_is_not_treated_as_a_pass():
    with pytest.raises(ValueError, match='missing paired'):
        audit(factor_lines()[:1], DECISIONS)
