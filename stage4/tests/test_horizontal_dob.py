from dataclasses import replace
from math import exp, hypot, pi
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from horizontal_dob import AppliedThrustInterval, HorizontalDOB, HorizontalDOBConfig, HorizontalMotion


START = 2_000_000_000
MS = 1_000_000
CFG = HorizontalDOBConfig(
    (70.231,62.031),(1.65,11.30),(80.28,44.25),
    filter_tau_s=.40,max_compensation_n=10.,max_age_ns=250*MS,
    min_interval_ns=10*MS,max_interval_ns=150*MS,
)


def motion(t, v=(0.,0.), yaw=0., epoch='a'):
    return HorizontalMotion(START+t*MS,epoch,v,yaw)


def thrust(a, b, force=(0.,0.), epoch='a'):
    return AppliedThrustInterval(START+a*MS,START+b*MS,epoch,force)


def test_estimates_actuator_force_balance_in_b1_side_current_at_hold():
    dob = HorizontalDOB(CFG)
    assert dob.observe(START,motion(0)).status == 'warming_up'
    # Simulated measured sway holds v=0 against a 0.30 m/s eastward current
    # with the nominal sway drag law. Current is not an observer input.
    current_force = 11.30*.30 + 44.25*.30**2
    last = dob.observe(START+100*MS,motion(100),thrust(0,100,(0.,-current_force)))
    assert last.raw_residual_ne_n == pytest.approx((0.,current_force))
    assert last.disturbance_ne_n[1] == pytest.approx(current_force*(1-exp(-.1/.4)))
    for t in range(200,2200,100):
        last = dob.observe(START+(t+60)*MS,motion(t),thrust(t-100,t,(0.,-current_force)))
    assert last.status == 'updated'
    assert last.cancellation_ne_n == pytest.approx((0.,-current_force),abs=.04)


def test_still_water_drag_and_inertia_explain_applied_force_with_yawed_body():
    dob = HorizontalDOB(CFG)
    # Facing east. The North acceleration belongs to negative body sway.
    old, new = motion(0,(.03,.2),pi/2), motion(100,(.04,.19),pi/2)
    assert dob.observe(START,old).status == 'warming_up'
    # Independent expected inertial force and passive damping on each world axis.
    force = (
        62.031*.1 + 11.30*.035 + 44.25*(.03**2+.04**2)/2,
        -70.231*.1 + 1.65*.195 + 80.28*(.20**2+.19**2)/2,
    )
    measured = dob.observe(START+100*MS,new,thrust(0,100,force))
    assert measured.raw_residual_ne_n == pytest.approx((0.,0.),abs=1e-12)
    assert measured.cancellation_ne_n == pytest.approx((0.,0.),abs=1e-12)


def test_repeated_update_preserves_bounded_current_candidate_until_invalid():
    dob = HorizontalDOB(CFG)
    dob.observe(START,motion(0))
    for t in range(100,3100,100):
        interval = thrust(t-100,t,(-50.,50.))
        obs = dob.observe(START+t*MS,motion(t),interval)
        assert hypot(*obs.cancellation_ne_n) <= 10.
    assert obs.raw_residual_ne_n == (50.,-50.)
    assert hypot(*obs.cancellation_ne_n) == pytest.approx(10.,abs=.01)
    assert obs.cancellation_ne_n[0]<0<obs.cancellation_ne_n[1]
    same = dob.observe(START+3020*MS,motion(3000),interval)
    assert same.status == 'unchanged'
    assert same.cancellation_ne_n == obs.cancellation_ne_n
    stale = dob.observe(START+3251*MS,motion(3000),interval)
    assert stale.status == 'motion_unavailable'
    assert stale.cancellation_ne_n == (0.,0.)
    assert dob.observe(START+3260*MS,motion(3260)).status == 'warming_up'


@pytest.mark.parametrize('invalid',[
    None, thrust(0,90), thrust(10,100), thrust(0,100,epoch='b'), thrust(0,100,(0.,float('nan'))),
])
def test_rejects_missing_noncoincident_or_nonfinite_actuation_before_compensating(invalid):
    dob = HorizontalDOB(CFG)
    dob.observe(START,motion(0))
    result = dob.observe(START+100*MS,motion(100),invalid)
    assert result.status == 'thrust_unavailable'
    assert result.cancellation_ne_n == (0.,0.)
    result = dob.observe(START+200*MS,motion(200),thrust(100,200))
    assert result.status == 'updated'
    assert result.cancellation_ne_n == (0.,0.)


def test_clock_epoch_and_source_cadence_cancel_compensation():
    dob = HorizontalDOB(CFG)
    dob.observe(START,motion(0))
    assert dob.observe(START+100*MS,motion(100),thrust(0,100,(0.,-5.))).cancellation_ne_n[1] < 0
    assert dob.observe(START+150*MS,motion(150,epoch='b')).status == 'epoch_changed'
    too_fast = dob.observe(START+155*MS,motion(155,epoch='b'),thrust(150,155,(0.,4.),epoch='b'))
    too_slow = dob.observe(START+320*MS,motion(320,epoch='b'),thrust(155,320,(0.,4.),epoch='b'))
    assert too_fast.status == too_slow.status == 'motion_interval_invalid'
    assert too_fast.cancellation_ne_n == too_slow.cancellation_ne_n == (0.,0.)
    altered_duplicate = dob.observe(START+321*MS,motion(320,(0.,1.),epoch='b'))
    assert altered_duplicate.status == 'motion_not_monotonic'
    assert dob.observe(START+1*MS,motion(1)).status == 'clock_invalid'
    assert dob.observe(START+2*MS,motion(2)).cancellation_ne_n == (0.,0.)


def test_config_rejects_invalid_mass_damping_force_or_time():
    for invalid in (dict(effective_mass_kg=(0.,5.)),dict(linear_damping=(0.,-1.)),
                    dict(filter_tau_s=0.),dict(max_compensation_n=float('inf')),
                    dict(max_interval_ns=CFG.max_age_ns+1)):
        with pytest.raises(ValueError,match='invalid horizontal DOB configuration'):
            replace(CFG,**invalid)
