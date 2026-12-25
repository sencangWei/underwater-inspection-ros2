from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_native_equivalence import compare_states, removal_summary, removal_trace
from run_b0_native_timing_replay import diagnostic_environment


def test_equivalent_quaternion_sign_and_full_status_on_exact_stamps():
    state = dict(source_ns=20,frame='world',child='world',position=(0,0,0),
                 quaternion=(0,0,0,1),linear=(0,0,0),angular=(0,0,0))
    cov = np.eye(6).ravel().tolist()
    quality = dict(horizontal_valid=True,horizontal_axes_only=False,
                   covariance_source='test',pose_covariance=cov,twist_covariance=cov)
    result = compare_states({20:state},{20:dict(state,quaternion=(0,0,0,-1))},{20:quality},{20:quality})
    assert result['same_pose_ticks'] and result['same_quality_ticks']
    assert result['orientation_difference_deg']['maximum']==0
    assert result['pose_covariance_relative_frobenius_difference']['maximum']==0
    assert result['exact_pose_rows']==0


def test_replay_flags_cannot_replace_default_estimation_contract():
    flags = ['STAGE2_B0_PIPE_LATENCY_TRACE','STAGE2_B0_MARGINAL_LATENCY_TRACE']
    switch = 'STAGE2_B0_MARGINAL_AFFECTED_CACHE'
    assert set(diagnostic_environment(flags,[switch]))=={*flags,switch}
    with pytest.raises(ValueError):
        diagnostic_environment(flags,['STAGE2_PUBLISH_COVARIANCE'])
    with pytest.raises(ValueError):
        diagnostic_environment(flags+[flags[0]],[])


def test_removal_trace_sums_partial_buckets_on_exact_stamp_without_mixing_stages():
    line = ('[B0_MARGINAL_REMOVE] frame_ns=10 residual_calls=2 ceres_residual_ns=1000000 '
            'bookkeep_residual_ns=500000 parameter_calls=1 ceres_parameter_ns=2000000 bookkeep_parameter_ns=800000')
    rows,enabled = removal_trace(['[B0_MARGINAL_FAST_REMOVAL] enabled=1',line,line],10,20)
    result = removal_summary(rows)
    assert enabled=={1}
    assert result['frames']==1 and result['residual_calls']==4
    assert result['ceres_residual_ms']['maximum']==2.
    assert result['bookkeep_residual_ms']['maximum']==1.
