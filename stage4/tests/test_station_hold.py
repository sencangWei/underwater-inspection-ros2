from math import dist, hypot
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from station_hold import (JoystickSample, PoseSample, StationHold, StationHoldConfig, VelocitySample,
                          brake_force_with_near_zero_guard, horizontal_brake_force)


T = 2_000_000_000
MS = 1_000_000
CFG = StationHoldConfig(brake_dwell_ns=60*MS,speed_filter_tau_s=.02)
ALLOW = lambda _: True


def step(hold, t, *, axes=0., speed=0., x=0., y=0., epoch='a', joy_t=None,
         pose_t=None, speed_t=None, permission=ALLOW, enabled=True, trigger_pose=None):
    now = T+t*MS
    joy = JoystickSample(T+(t if joy_t is None else joy_t)*MS,(axes,0.,0.,0.))
    pose = PoseSample(T+(t if pose_t is None else pose_t)*MS,epoch,(x,y),2.6,.3)
    velocity = VelocitySample(T+(t if speed_t is None else speed_t)*MS,epoch,(speed,0.))
    return hold.step(now,joy,pose,velocity,enabled=enabled,can_move=permission,
                     trigger_pose=trigger_pose)


def arm(hold, *, speed=.3):
    assert step(hold,0,axes=.5,speed=speed).mode=='manual'
    cmd = step(hold,20,speed=speed)
    assert cmd.reason=='locked_on_release'
    assert cmd.reset_integrators and cmd.mode=='brake'
    assert cmd.velocity_ne_mps==(0.,0.)
    assert cmd.target==PoseSample(T+20*MS,'a',(0.,0.),2.6,.3)


def test_capture_on_aligned_edge_not_on_first_centred_or_stale_pose():
    h = StationHold(CFG)
    assert step(h,0).target is None
    step(h,20,axes=.5)
    assert step(h,40,pose_t=38).reason=='release_pose_not_aligned'
    assert step(h,60).target is None
    step(h,80,axes=-.6)
    target = PoseSample(T+100*MS,'a',(4.,2.),1.2,-.8)
    cmd = step(h,120,joy_t=100,x=4.1,y=2.3,trigger_pose=target)
    assert cmd.target==target and cmd.reset_integrators
    assert not step(h,140,joy_t=100,x=4.1).reset_integrators


def test_brake_dwell_needs_distinct_recent_source_samples_and_filtered_speed():
    h = StationHold(CFG)
    arm(h)
    assert step(h,40,speed=.01,x=.15).mode=='brake'
    assert step(h,60,speed=.01,x=.15).mode=='brake'
    low = step(h,80,speed=.01,x=.15)
    assert low.filtered_speed_mps<.05 and low.mode=='brake'
    assert step(h,120,speed=.01,speed_t=80,x=.15).mode=='brake'
    assert step(h,140,speed=.01,x=.15).mode=='return'


def test_low_speed_jitter_resets_dwell_and_rebrake_retains_lock_point():
    h = StationHold(CFG)
    arm(h,speed=0.)
    assert step(h,40).mode=='brake'
    assert step(h,60,speed=.12).mode=='brake'
    assert step(h,80).mode=='brake'
    assert step(h,100).mode=='brake'
    assert step(h,120).mode=='brake'
    cmd = step(h,140)
    assert cmd.mode=='hold'
    rebound = step(h,160,speed=.25,x=.13)
    assert rebound.mode=='brake' and rebound.reason=='rebrake'
    assert rebound.velocity_ne_mps==(0.,0.)
    assert rebound.target==cmd.target and not rebound.reset_integrators


def test_return_command_respects_direction_veto_and_speed_acceleration_caps():
    h = StationHold(CFG)
    arm(h,speed=0.)
    for t in (40,60,80):
        assert step(h,t,x=1.,y=2.).mode=='brake'
    checked = []
    def blocked(v):
        checked.append(v)
        return False
    denied = step(h,100,x=1.,y=2.,permission=blocked)
    assert denied.mode=='return' and denied.reason=='return_direction_restricted'
    assert len(checked)==1 and checked[0][0]<0 and checked[0][1]<0
    assert denied.velocity_ne_mps==(0.,0.)
    v = (0.,0.)
    for t in range(120,900,20):
        ref = step(h,t,x=1.,y=2.).velocity_ne_mps
        assert hypot(*ref)<=CFG.return_speed_mps+1e-10
        assert dist(v,ref)<=CFG.return_accel_mps2*.02+1e-10
        v = ref
    assert hypot(*v)==pytest.approx(CFG.return_speed_mps)
    veto = step(h,900,x=1.,y=2.,permission=None)
    assert veto.velocity_ne_mps==(0.,0.)
    assert step(h,920,x=.03,y=.01).mode=='hold'


def test_manual_takeover_is_immediate_and_new_release_can_rearm():
    h = StationHold(CFG)
    arm(h)
    cmd = step(h,40,axes=-.7,speed_t=-500)
    assert cmd.mode=='manual' and cmd.reason=='manual_takeover'
    assert cmd.target is None and cmd.velocity_ne_mps==(0.,0.)
    assert cmd.reset_integrators and cmd.manual_axes==(-.7,0.,0.,0.)
    assert step(h,60,x=2.).target.ne_m==(2.,0.)


@pytest.mark.parametrize('bad,expected', [
    ({'joy_t':-400},'invalid_or_stale_joystick'),
    ({'joy_t':80},'invalid_or_stale_joystick'),
    ({'speed_t':-400},'invalid_or_stale_feedback'),
    ({'speed_t':80},'invalid_or_stale_feedback'),
    ({'pose_t':-400},'invalid_or_stale_feedback'),
    ({'pose_t':80},'invalid_or_stale_feedback'),
    ({'speed':float('nan')},'invalid_or_stale_feedback'),
    ({'epoch':'b'},'estimator_epoch_changed'),
    ({'enabled':False},'auxiliary_disabled'),
])
def test_invalid_active_input_drops_hold_without_rearm(bad,expected):
    h = StationHold(CFG)
    arm(h)
    cmd = step(h,40,**bad)
    assert cmd.mode=='manual' and cmd.reason==expected and cmd.reset_integrators
    assert cmd.target is None and cmd.velocity_ne_mps==(0.,0.)
    assert step(h,60,epoch=bad.get('epoch','a')).target is None
    step(h,80,axes=.6,epoch=bad.get('epoch','a'))
    assert step(h,100,epoch=bad.get('epoch','a')).mode=='brake'


def test_timeout_and_missing_or_replayed_input_never_rearm_from_centre():
    h = StationHold(StationHoldConfig(brake_dwell_ns=60*MS,brake_timeout_ns=100*MS))
    arm(h)
    assert step(h,60,speed=.35).mode=='brake'
    cmd = step(h,120,speed=.35)
    assert cmd.reason=='brake_timeout' and cmd.reset_integrators
    assert step(h,140,joy_t=120).target is None
    step(h,160,axes=.4)
    assert h.step(T+180*MS,None,None,None,enabled=True).reason=='invalid_or_stale_joystick'
    assert step(h,200).target is None
    step(h,220,axes=.4)
    assert step(h,240).mode=='brake'
    assert step(h,230).reason=='invalid_source_clock'
    assert step(h,260).target is None


def test_old_offcentre_input_expires_between_messages():
    h = StationHold(CFG)
    step(h,0,axes=.5)
    assert step(h,300).target is None


def test_rejects_same_stamp_with_conflicting_values():
    h = StationHold(CFG)
    arm(h)
    assert step(h,40,speed=.2,speed_t=20).reason=='inconsistent_velocity_stamp'
    step(h,60,axes=.5)
    assert step(h,80,joy_t=60).reason=='inconsistent_joystick_stamp'
    assert step(h,100).target is None



def test_return_speed_and_overspeed_use_distinct_thresholds():
    h = StationHold(CFG)
    arm(h, speed=0.)
    for t in (40, 60, 80, 100):
        cmd = step(h,t,x=1.)
    assert cmd.mode=='return'
    for t in range(120, 1_000, 20):
        cmd = step(h,t,x=1.,speed=-.15)
        assert cmd.mode=='return'
    assert hypot(*cmd.velocity_ne_mps)==pytest.approx(CFG.return_speed_mps)
    assert step(h,1_100,x=1.,speed=-.3).reason=='rebrake'


def test_return_guard_cannot_trip_at_command_cap():
    with pytest.raises(ValueError,match='invalid station hold configuration'):
        StationHoldConfig(return_rebrake_mps=.15)


def test_proportional_brake_never_keeps_reverse_at_zero_or_past_zero():
    gains = (140.,124.)
    assert horizontal_brake_force((1.,-1.),gains,55.) == (-55.,55.)
    assert horizontal_brake_force((0.,0.),gains,55.) == (0.,0.)
    assert horizontal_brake_force((-.03,.03),gains,55.) == pytest.approx((4.2,-3.72))


def test_near_zero_guard_preserves_fast_braking_but_drops_residual_force():
    def force(v, f):
        return brake_force_with_near_zero_guard((v,), (f,), (140.,), 55., .05, .09)[0]
    assert force(.30,-52.) == -52.
    assert force(.002,-19.32) == pytest.approx(-.28)
    assert force(-.03,-12.) == pytest.approx(4.2)
    assert force(0.,-28.) == 0.
    assert force(.07,-26.) == pytest.approx((-26.-9.8)/2)
