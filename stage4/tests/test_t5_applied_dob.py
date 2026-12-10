from math import pi
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from horizontal_dob import DisturbanceObservation
from station_hold import HoldCommand, PoseSample, VelocitySample
from t5_applied_dob import AppliedDOB, TICK_NS, compensated_force, config_from


START = 1_000_000_000
AXES = np.vstack((np.eye(3),np.zeros((5,3))))


def dob():
    cfg=config_from(dict(mass=20.,added_mass_diag=(50.,42.),linear_damping_diag=(1.,2.),quad_damping_diag=(3.,4.)))
    return AppliedDOB(cfg,AXES)


def motion(t,epoch='test'):
    return VelocitySample(t,epoch,(0.,0.))


def test_actual_steps_are_exact_projected_and_duplicate_safe():
    node=dob()
    assert node.update(START,motion(START),pi/2).status=='warming_up'
    for i,f in enumerate((3.,5.),1):
        node.on_force(START+i*TICK_NS,'bluerov2',(f,0.,0.,0.,0.,0.,0.,0.))
    end=START+2*TICK_NS
    node.on_force(end+TICK_NS,'bluerov2',(50.,0.,0.,0.,0.,0.,0.,0.))
    r=node.update(end,motion(end),pi/2)
    assert r.status=='updated'
    assert r.raw_residual_ne_n==pytest.approx((0.,-4.))
    assert node.update(end+1,motion(end),pi/2).status=='unchanged'
    assert not node.qualified(end)


def test_five_step_join_does_not_assume_a_missing_force_sample():
    for missing in (0,3):
        node=dob()
        node.update(START,motion(START),0.)
        for i in range(1,6):
            if i!=missing:
                node.on_force(START+i*TICK_NS,'bluerov2',(5.,0.,0.,0.,0.,0.,0.,0.))
        end=START+5*TICK_NS
        r=node.update(end,motion(end),0.)
        assert r.status==('thrust_unavailable' if missing else 'updated')
        if not missing:
            assert r.raw_residual_ne_n==pytest.approx((-5.,0.))


def test_missing_conflicting_and_wrong_epoch_reset_feedforward_qualification():
    node=dob()
    node.update(START,motion(START),0.)
    for i in range(1,29):
        t=START+i*TICK_NS
        node.on_force(t,'bluerov2',(3.,0.,0.,0.,0.,0.,0.,0.))
        node.update(t,motion(t),0.)
    end=START+28*TICK_NS
    assert node.qualified(end)
    t=end+TICK_NS
    node.on_force(t,'bluerov2',(4.,0.,0.,0.,0.,0.,0.,0.))
    node.on_force(t,'bluerov2',(6.,0.,0.,0.,0.,0.,0.,0.))
    assert node.update(t,motion(t),0.).status=='warming_up'
    assert not node.qualified(t)
    t+=TICK_NS
    assert node.update(t,motion(t,'new'),0.).status=='epoch_changed'
    assert not node.qualified(t)


def test_force_fault_or_motion_older_than_dob_budget_does_not_reuse_last_estimate():
    node=dob()
    node.update(START,motion(START),0.)
    t=START+TICK_NS
    node.on_force(t,'bluerov2',(3.,0.,0.,0.,0.,0.,0.,0.))
    assert node.update(t,motion(t),0.).status=='updated'
    node.on_force(t,'wrong_frame',(3.,0.,0.,0.,0.,0.,0.,0.))
    assert node.update(t+1,motion(t),0.).status=='warming_up'
    t+=TICK_NS
    node.on_force(t,'bluerov2',(3.,0.,0.,0.,0.,0.,0.,0.))
    assert node.update(t,motion(t),0.).status=='updated'
    assert node.update(t+4*TICK_NS+1,motion(t),0.).status=='motion_unavailable'


def test_cancellation_requires_permission_and_replaces_integral():
    state=PoseSample(START,'epoch',(0.,0.),2.5,0.)
    debug=dict(p_term=np.array([3.,40.]),d_term=np.array([2.,20.]),i_term=np.array([200.,200.]))
    result=DisturbanceObservation('updated',cancellation_ne_n=(1.,4.))
    allowed=HoldCommand('return','returning',target=state,translation_permitted=True)
    assert compensated_force(allowed,debug,result,True,0.,55.)==pytest.approx((6.,55.))
    allowed=HoldCommand('hold','holding',target=state,translation_permitted=True)
    assert compensated_force(allowed,debug,result,True,pi/2,55.)==pytest.approx((9.,55.))
    for command in (HoldCommand('return','return_direction_restricted',target=state),
                    HoldCommand('brake','braking',target=state,translation_permitted=True),
                    HoldCommand('return','returning',translation_permitted=True)):
        assert compensated_force(command,debug,result,True,0.,55.) is None
    assert compensated_force(allowed,debug,result,False,0.,55.) is None
    assert compensated_force(allowed,debug,DisturbanceObservation('thrust_unavailable'),True,0.,55.) is None
