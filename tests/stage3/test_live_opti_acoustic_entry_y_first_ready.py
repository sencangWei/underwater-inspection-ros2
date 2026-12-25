from math import radians
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from live_opti_acoustic_entry_corner_transfer import (NS, YSettle, reference_y_first_ready,
                                                       reference_y_settled, within_corridor)

ANCHOR = np.array([-5.15,0.,2.5,.17])


def update(gate,time_ms,yaw,*,age_ms=50,paused=False):
    tick = time_ms * 1_000_000
    sample = (np.array([0.,0.,0.,0.,0.,yaw]),None,tick-age_ms*1_000_000)
    return gate.update(ANCHOR,tick/NS,tick,sample,paused)


@pytest.mark.parametrize('slot,enter',[('y_reference',9000),('y_query',31000)])
def test_starts_at_receipt_of_first_complete_chain_and_uses_full_four_seconds(slot,enter):
    gate = YSettle(first_ready=True)
    wanted = reference_y_settled(ANCHOR,enter*.001)[3]
    for ms in range(enter+100,enter+900,100):
        target,decisions = update(gate,ms,wanted)
        assert target[3]==wanted and not any(d['window']==slot for d in decisions)
    target,decisions = update(gate,enter+900,wanted)
    proof, = (d for d in decisions if d['window']==slot)
    assert proof['approved'] and proof['sweep_start_active_s']==pytest.approx((enter+900)*.001)
    assert proof['sweep_start_source_ns']==(enter+900)*1_000_000
    assert proof['source_duration_ns']==800_000_000 and target[3]==pytest.approx(wanted)
    assert proof['samples'][-1]['source_ns']+50_000_000==proof['sweep_start_source_ns']
    targets = [update(gate,round(enter+900+4000*j/3),wanted)[0][3] for j in range(1,4)]
    np.testing.assert_allclose(targets,[wanted+radians(4.),wanted,wanted+radians(4.)],atol=1e-7)
    assert update(gate,enter+7500,wanted)[0][3]==pytest.approx(targets[-1])


def test_late_fresh_chain_after_deadline_never_starts():
    gate = YSettle(first_ready=True)
    yaw = reference_y_settled(ANCHOR,9.)[3]
    for ms in range(12250,13000,100):
        update(gate,ms,yaw)
    target,(proof,) = update(gate,13050,yaw)
    assert not proof['approved'] and proof['sweep_start_active_s'] is None
    assert update(gate,15000,yaw)[0][3]==target[3]==yaw


def test_stale_feedback_breaks_chain_and_is_logged_without_weakening_threshold():
    gate = YSettle(first_ready=True)
    yaw = reference_y_settled(ANCHOR,9.)[3]
    for ms in range(9100,9700,100):
        update(gate,ms,yaw)
    update(gate,9700,yaw,age_ms=201)
    for ms in range(9800,10600,100):
        _,proofs = update(gate,ms,yaw)
        assert not proofs
    _,(proof,) = update(gate,10600,yaw)
    assert proof['resets']=={'missing_or_stale':1} and proof['source_duration_ns']==800_000_000


def test_resume_source_fence_rejects_prior_pause_frame_even_if_fresh_at_recovery():
    gate = YSettle(first_ready=True)
    yaw = reference_y_settled(ANCHOR,9.)[3]
    update(gate,9100,yaw)
    update(gate,10300,yaw,paused=True)
    # The first horizontal-valid sample after release was sourced within the
    # old tracking pause. Counting it produces a falsely qualified .80 s chain.
    update(gate,10400,yaw,age_ms=100)
    for ms in range(10500,11300,100):
        _,proofs = update(gate,ms,yaw,age_ms=100)
        assert not proofs
    assert gate.samples['y_reference'][-1]['source_ns']-gate.samples['y_reference'][0]['source_ns']==700_000_000
    _,(decision,) = update(gate,11300,yaw,age_ms=100)
    assert decision['approved'] and decision['source_duration_ns']==800_000_000
    assert decision['resume_source_ns']==10_400_000_000
    assert decision['samples'][0]['source_ns']==decision['resume_source_ns']


def test_unchanged_xyz_and_transition_for_under_budget_or_skipped_scans():
    for starts in ({},{'y_reference':11.38,'y_query':33.95},{'y_reference':13.,'y_query':35.}):
        for time in np.linspace(0.,57.,571):
            received = {k:v for k,v in starts.items() if v<=time}
            pose = reference_y_first_ready(ANCHOR,time,received)
            assert within_corridor(ANCHOR,pose)
            np.testing.assert_array_equal(pose[:3],reference_y_settled(ANCHOR,time)[:3])
        for t in (17.,39.):
            a,b = (reference_y_first_ready(ANCHOR,t+s,starts) for s in (-1e-6,1e-6))
            assert abs(a[3]-b[3])<1e-8
