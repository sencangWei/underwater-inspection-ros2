from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import pytest

from audit_t2_paired_marginals import acoustic_attachment_diagnostics, displacement_error_axes, timeline


def test_acoustic_application_timeline_counts_causal_in_task_factor_only():
    base = dict(decision='FACTOR',reference_ns=1_000_000_000,moving_ns=2_000_000_000,
                available_ns=3_000_000_000,frame_ns=4_000_000_000,
                pre_fit_error_m=.2,post_fit_error_m=.15)
    rows = [base,{**base,'decision':'PROBE'},{**base,'frame_ns':11_000_000_000}]
    result = acoustic_attachment_diagnostics(rows,0,10_000_000_000)
    assert result['attachment_timeline'] == dict(count=1,first_s=4.0,last_s=4.0,longest_gap_s=6.0)
    assert result['applied_factors'][0]['post_fit_m']==.15
    with pytest.raises(ValueError,match='noncausal'):
        acoustic_attachment_diagnostics([{**base,'frame_ns':2_500_000_000}],0,10_000_000_000)


def test_timeline_counts_unique_ticks_and_includes_unobserved_tail():
    ns = 1_000_000_000
    assert timeline([102*ns, 101*ns, 102*ns], 100*ns, 105*ns) == dict(
        count=2, first_s=1., last_s=2., longest_gap_s=3.)
    assert timeline([], 100*ns, 105*ns) == dict(
        count=0, first_s=None, last_s=None, longest_gap_s=5.)


def test_fixed_distance_error_localizes_to_the_held_axis():
    def sample(i, p):
        return SimpleNamespace(stamp=i*100_000_000,pos=p,quat=(0,0,0,1))
    ref = [sample(i,(0,i*.125,0)) for i in range(9)]
    est = [sample(i,(0,0,0)) for i in range(9)]
    result = displacement_error_axes(est,ref,ref)
    assert result['count'] == 5
    assert np.allclose(result['rms_frd_m'],[0.,.5,0.])
