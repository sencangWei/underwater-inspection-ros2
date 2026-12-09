from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from acoustic_xy_guard import FRESH_NS, NS, XYGuard, heading, parse_pair


def target(g,t):
    return g.step(int(t*NS),[.02*t,.005*t],[1.,0.])


def guard():
    log=[]
    g=XYGuard(lambda event,**kw:log.append((event,kw)))
    for t in range(1,51):
        target(g,t/10)
    return g,log


def wire(ref=2,mov=5,avail=5.5,first=1.5,last=5.4,x=.03,y=.03):
    return " ".join(map(str,[*(round(i*NS) for i in (ref,mov,avail,first,last)),x,y]))


def test_source_time_and_smooth_output():
    g,log=guard()
    g.enqueue(wire(),5_500_000_000)
    before=target(g,5.4)
    assert before[2]["status"]=="no_acoustic_update"
    admitted=target(g,5.5)
    assert admitted[2]["status"]=="acoustic_recent"
    assert admitted[0]==pytest.approx([0,0])
    assert admitted[1]==pytest.approx([0,0])
    after=target(g,6)
    # Forward .03 m was less than native .06 m and right positive maps to -y.
    assert after[0][0]<0 and after[0][1]<0 and after[1][0]<0 and after[1][1]<0
    assert log[-1][1]["source_ns"]>=log[-1][1]["available_ns"]


def test_stale_tail_decays_drift_velocity_and_does_not_snap_position():
    g,_=guard()
    g.enqueue(wire(),5_500_000_000)
    target(g,5.5)
    last=target(g,11.5)
    assert last[2]["acoustic_age_ns"]==FRESH_NS
    late=target(g,12.0)
    assert late[2]["status"]=="inertial_degraded"
    assert late[2]["horizontal_control_valid"] is False
    assert abs(late[1][0])<abs(last[1][0])
    assert abs(late[0][0]-last[0][0])<.01
    assert target(g,16.0)[1]==pytest.approx([0,0],abs=1e-5)


def test_gross_outlier_and_overlapping_support_rejected():
    g,log=guard()
    g.enqueue(wire(x=6),5_500_000_000)
    g.enqueue(wire(),5_500_000_000)
    assert target(g,5.6)[0]==pytest.approx([0,0])
    reasons=[data["reason"] for event,data in log if event=="rejected"]
    assert "duplicate or overlapping acoustic source support" in reasons
    assert "outside horizontal innovation or correction bound" in reasons


def test_acceptance_requires_both_real_raw_brackets_and_age():
    g,log=guard()
    g.enqueue(wire(ref=.05,first=.01),5_500_000_000)
    target(g,5.6)
    assert log[-1][1]["reason"]=="no causal raw odometry bracket"
    g.enqueue(wire(ref=6,mov=7.5,avail=8,first=5.8,last=7.99),8_000_000_000)
    target(g,10)
    assert log[-1][1]["reason"]=="measurement expired before a raw odometry state"


def test_world_heading_is_quaternion_sign_invariant():
    assert heading([0,0,2**-.5,2**-.5])==pytest.approx([0,1],abs=1e-12)
    assert heading([0,0,-2**-.5,-2**-.5])==pytest.approx([0,1],abs=1e-12)
    with pytest.raises(ValueError):
        heading([0,2**-.5,0,2**-.5])
    with pytest.raises(ValueError):
        parse_pair(wire(x=float("inf")))
