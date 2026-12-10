import sys
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from measure_hold_actuation import analyze


def test_signed_steady_and_response_thresholds():
    t0=100.
    rows=[(t0+.05,-2.),(t0+.20,-12.)]
    rows.extend((t0+1.12+i*.02,-17.) for i in range(12))
    step,=analyze(rows,[(t0,.03,.003,-1.)],20.)['steps']
    assert step['plateau_n']==-17.
    assert step['wrench_to_10pct_thrust_s']==pytest.approx(.05)
    assert step['wrench_to_63pct_thrust_s']==pytest.approx(.20)
    assert step['route_odom_age_s_at_wrench']==.03


def test_rejects_wrong_physical_thrust_sign():
    rows=[(1.12+i*.02,17.) for i in range(12)]
    with pytest.raises(ValueError,match='settled measurements'):
        analyze(rows,[(0.,.03,.003,-1.)],20.)
