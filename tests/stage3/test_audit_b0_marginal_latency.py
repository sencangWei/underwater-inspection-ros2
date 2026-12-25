from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_marginal_latency import COUNTS, PHASES, distribution, parse_marginal


def test_marginal_trace_names_nested_spans_and_sizes_without_summing_them():
    fields = dict.fromkeys(PHASES,2_000_000)
    fields.update(dict.fromkeys(COUNTS,12),total_ns=20_000_000,eliminate_ns=7_000_000)
    text = '[B0_MARGINAL_LATENCY] frame_ns=103 success=1 '+' '.join(f'{k}={v}' for k,v in fields.items())
    trace = parse_marginal([text],100,106)
    stats = distribution(list(trace.values()))
    assert stats['total_ms']['median']==20.
    assert stats['eliminate_ms']['median']==7.
    assert stats['hessian_dim_in']['maximum']==12.
    assert parse_marginal([text],104,110)=={}
    with pytest.raises(ValueError,match='duplicate'):
        parse_marginal([text,text],100,106)
