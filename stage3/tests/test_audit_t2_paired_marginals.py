from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from audit_t2_paired_marginals import displacement_error_axes, timeline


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
