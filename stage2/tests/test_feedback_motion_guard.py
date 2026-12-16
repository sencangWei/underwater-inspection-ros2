"""Opt-in B0 SVIn2 feedback guard. Sensor timestamps, not callbacks, drive recovery."""

import numpy as np
import pytest

from test_feedback_contract import BASE, MS, WALL, native, press, ready, status


def sample(router, index, x, vx=0., sigma=.002, *, valid=True):
    tick, wall = BASE+index*100*MS, WALL+index*100*MS
    router.observe_clock(tick,wall)
    router.observe_pressure(press(tick),wall)
    twist = np.diag([sigma**2,.001**2,1.,1.,1.,1.])
    odom = native(tick,position=(x,0.,0.),linear_velocity=(vx,0.,0.),
                  twist_covariance=tuple(twist.ravel()))
    router.observe_odom('svin2',odom,wall)
    router.observe_status('svin2',status(tick,valid),wall)
    return router.evaluate(wall)


def test_motion_rejects_jump_and_recovers_only_on_new_pairs():
    router = ready(svin2_motion_guard='1')
    assert sample(router,0,0.,.2).odometry
    assert sample(router,1,.02,.2).odometry
    jump = sample(router,2,.065,.2)
    assert jump.odometry is None
    assert jump.status['svin2_motion_reason']=='xy_step'
    assert jump.status['svin2_motion_step_m']==pytest.approx(.025)
    assert not jump.status['horizontal_valid'] and not jump.status['full_state_valid']
    assert jump.status['depth_valid'] and router.emitted_pressure(WALL+200*MS)
    for _ in range(6):
        assert router.evaluate(WALL+200*MS).status==jump.status
    hold = sample(router,3,.085,.2)
    assert hold.status['svin2_motion_guard']=='recovering' and hold.odometry is None
    for _ in range(6):
        assert router.evaluate(WALL+300*MS).status==hold.status
    assert sample(router,4,.105,.2).odometry is None
    assert sample(router,5,.125,.2).odometry


def test_motion_drift_window_is_signed_and_expires():
    router = ready(svin2_motion_guard='1')
    for i in range(5):
        assert sample(router,i,.009*i).odometry
    drift = sample(router,5,.045)
    assert drift.odometry is None and drift.status['svin2_motion_reason']=='xy_window'
    assert drift.status['svin2_motion_window_m']==pytest.approx(.045)
    for i in range(6,14):
        state = sample(router,i,.045)
    assert state.odometry
    for i in range(14,24):
        assert sample(router,i,.045+.015*(i%2)).odometry


def test_uncertainty_guard_resets_after_provider_change():
    router = ready(svin2_motion_guard='1')
    router.observe_provider('odometry',b'a')
    assert sample(router,0,0.).odometry
    unstable = sample(router,1,0.,sigma=.012)
    assert unstable.odometry is None
    assert unstable.status['svin2_motion_reason']=='xy_velocity_uncertain'
    assert unstable.status['svin2_motion_velocity_sigma_m_s']==pytest.approx(.012)
    router.observe_provider('odometry',b'b')
    for i in range(2,5):
        router.observe_clock(BASE+i*100*MS,WALL+i*100*MS)
    assert sample(router,5,3.).odometry


def test_monitor_is_nonblocking_and_default_contract_unchanged():
    monitor = ready(svin2_motion_guard='monitor')
    assert sample(monitor,0,0.).odometry
    result = sample(monitor,1,.08)
    assert result.odometry and result.status['svin2_motion_guard']=='rejected'
    assert result.status['reason']=='selected_source_admitted'
    assert not sample(monitor,2,.08,valid=False).odometry
    default = ready()
    assert sample(default,0,0.,sigma=1.).odometry
    assert 'svin2_motion_guard' not in sample(default,1,2.).status


def test_guard_requires_paired_native_feedback():
    with pytest.raises(ValueError):
        ready('fusion',svin2_motion_guard='1')
    with pytest.raises(ValueError):
        ready(svin2_motion_guard='1',require_source_status=False)
    with pytest.raises(ValueError):
        ready(svin2_motion_guard='typo')


def test_rejected_first_pair_cannot_establish_local_origin():
    router = ready(svin2_motion_guard='1')
    assert sample(router,0,3.,sigma=.012).odometry is None
    assert router.anchor is None and router.anchor_pressure_ns is None
    assert sample(router,1,3.).odometry is None
    assert sample(router,2,3.).odometry is None
    assert sample(router,3,3.005).odometry.position[:2]==pytest.approx((0.,0.))
    assert router.anchor.origin_stamp_ns==BASE+300*MS
