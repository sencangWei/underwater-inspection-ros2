from dataclasses import replace
from math import pi
from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from feedback_contract import (BODY_FRAME, LOCAL_FRAME, FeedbackContract, RawOdom,
                               RawPressure, TRUTH_CHILD, HORIZONTAL_AXES, covariance,
                               horizontal_covariance)


BASE = 5_000_000_000
WALL = 50_000_000_000
NS = 1_000_000_000
MS = 1_000_000
SCALE = 1031.*9.81
IDENTITY36 = tuple(np.eye(6).ravel())
NO_COVARIANCE = (0.,)*36


def ready(mode='svin2', **kwargs):
    router = FeedbackContract(mode,session_id='test',**kwargs)
    for index in range(3):
        router.observe_clock(BASE+(index-2)*10*MS,WALL+(index-2)*10*MS)
    return router


def native(source=BASE,**kwargs):
    obj = RawOdom(source,'world','world',(1.,2.,3.),(1.,0.,0.,0.),(1.,2.,3.),(0.,0.,.2),IDENTITY36,IDENTITY36)
    return replace(obj,**kwargs)


def press(tt=BASE-10*MS, depth=2.5):
    return RawPressure(tt,'bluerov2/pressure',SCALE*depth,400.)


def status(tt=BASE, valid=True,**kwargs):
    return dict(source_ns=tt,horizontal_valid=valid,**kwargs)


def admit(router, tick=BASE, wall=WALL):
    assert router.observe_pressure(press(tick-10*MS),wall)
    assert router.observe_odom('svin2',native(tick),wall)
    assert router.observe_status('svin2',status(tick),wall)
    return router.evaluate(wall)


def test_explicit_truth_and_disjoint_router_inputs():
    with pytest.raises(ValueError,match='explicit comparison'):
        FeedbackContract('truth')
    route = ready()
    truth = native(frame_id='world_ned',child_frame_id=TRUTH_CHILD,quaternion=(0.,0.,0.,1.))
    assert not route.observe_odom('truth',truth,WALL)
    assert not route.observe_odom('fusion',truth,WALL)
    assert route.evaluate(WALL).status['reason']=='no_selected_odometry'
    compare = ready('truth',truth_comparison=True)
    assert compare.observe_odom('truth',replace(truth,pose_covariance=NO_COVARIANCE,twist_covariance=NO_COVARIANCE),WALL)
    result = compare.evaluate(WALL)
    assert result.odometry.stamp_ns==BASE
    assert result.odometry.pose_covariance==NO_COVARIANCE
    assert result.status['truth_comparison'] is True


def test_same_stamped_quality_and_pressure_datum_with_frd_twist():
    route = ready()
    assert route.observe_pressure(press(),WALL)
    assert route.observe_odom('svin2',native(),WALL)
    assert route.observe_status('svin2',status(BASE-1),WALL)
    out = route.evaluate(WALL)
    assert (out.odometry,out.status['reason'],out.status['depth_valid'])==(None,'waiting_for_matching_source_status',True)
    assert route.observe_status('svin2',status(),WALL)
    out = route.evaluate(WALL)
    assert (out.odometry.stamp_ns,out.status['source_ns'],out.status['sample_time_raw_ns'])==(BASE,BASE,BASE)
    assert (out.odometry.frame_id,out.odometry.child_frame_id)==(LOCAL_FRAME,BODY_FRAME)
    assert out.odometry.position==pytest.approx((0.,0.,2.5))
    assert out.odometry.linear_velocity==pytest.approx((1.,-2.,-3.))
    assert out.odometry.twist_covariance==IDENTITY36
    assert out.status['pressure_datum_ns']==BASE-10*MS
    assert out.status['depth_variance_m2']==pytest.approx(400./SCALE**2)


def test_quality_refuses_default_covariance_even_with_happy_status():
    router = ready()
    router.observe_pressure(press(),WALL)
    router.observe_odom('svin2',native(pose_covariance=NO_COVARIANCE),WALL)
    router.observe_status('svin2',status(),WALL)
    out = router.evaluate(WALL)
    assert out.odometry is None and not out.status['horizontal_valid']
    assert out.status['depth_valid'] and out.status['reason']=='covariance_missing_or_invalid'


def test_evidence_sideband_is_explicit_and_rotates_covariance():
    router = ready(allow_status_covariance=True)
    router.observe_pressure(press(),WALL)
    router.observe_odom('svin2',native(pose_covariance=NO_COVARIANCE,twist_covariance=NO_COVARIANCE),WALL)
    full = np.eye(6)
    full[0,1] = full[1,0] = .2
    valid = tuple(full.ravel())
    router.observe_status('svin2',status(pose_covariance=valid,twist_covariance=valid,covariance_source='calibrated_sim_build'),WALL)
    out = router.evaluate(WALL)
    assert out.status['covariance_source']=='calibrated_sim_build'
    assert out.odometry.pose_covariance[1]==pytest.approx(-.2)
    assert out.odometry.twist_covariance[1]==pytest.approx(-.2)


@pytest.mark.parametrize('yaw0',[-pi+0.001,pi-0.001,pi/2])
def test_formal_visual_route_rotates_covariance_in_correct_reference_frames(yaw0):
    router = ready()
    world_from_ned = Rotation.from_matrix(np.diag([1.,-1.,-1.]))
    world_from_local = world_from_ned * Rotation.from_euler('z',yaw0)
    first = native(quaternion=tuple(world_from_local.as_quat()))
    router.observe_pressure(press(),WALL)
    router.observe_odom('svin2',first,WALL)
    router.observe_status('svin2',status(),WALL)
    result = router.evaluate(WALL)
    assert Rotation.from_quat(result.odometry.quaternion).as_euler('xyz')[2]==pytest.approx(0.,abs=1e-12)

    tick = BASE+100*MS
    router.observe_clock(tick,WALL+100*MS)
    world_from_body = world_from_local * Rotation.from_euler('xyz',[.12,-.07,.36])
    p = np.array(first.position)+world_from_local.apply([.9,.2,-.1])
    xy_cov = np.diag([1.,2.,5.,.2,.3,.7])
    xy_cov[1,4] = xy_cov[4,1] = .23
    sample = native(tick,position=tuple(p),quaternion=tuple(world_from_body.as_quat()),
        linear_velocity=tuple(world_from_body.apply([.31,.46,-.19])),pose_covariance=tuple(xy_cov.ravel()),
        twist_covariance=tuple(xy_cov.ravel()))
    router.observe_odom('svin2',sample,WALL+100*MS)
    router.observe_status('svin2',status(tick),WALL+100*MS)
    out = router.evaluate(WALL+100*MS).odometry
    assert out.position==pytest.approx((.9,.2,2.4))
    assert out.linear_velocity==pytest.approx((.31,.46,-.19))
    assert Rotation.from_quat(out.quaternion).as_euler('xyz')[2]==pytest.approx(.36)
    pose,jac = np.zeros((6,6)),np.zeros((6,6))
    pose[:3,:3] = pose[3:,3:] = world_from_local.inv().as_matrix()
    jac[:3,:3] = jac[3:,3:] = world_from_body.inv().as_matrix()
    assert np.array(out.pose_covariance).reshape(6,6)==pytest.approx(pose@xy_cov@pose.T)
    assert np.array(out.twist_covariance).reshape(6,6)==pytest.approx(jac@xy_cov@jac.T)


def marginal_packet(matrix):
    cov = np.full((6,6),None,dtype=object)
    cov[np.ix_(HORIZONTAL_AXES,HORIZONTAL_AXES)] = matrix
    return list(cov.ravel())


def horizontal_status(tick, matrix):
    c = marginal_packet(matrix)
    return status(tick,horizontal_axes_only=True,covariance_source='ceres_state_schur_projected_heading',
                  pose_covariance=c,twist_covariance=c)


def test_axis_only_packet_cannot_use_default_full_or_status_covariance_optin():
    for config in ({},{'allow_status_covariance':True}):
        router = ready(**config)
        router.observe_pressure(press(),WALL)
        router.observe_odom('svin2',native(),WALL)
        router.observe_status('svin2',horizontal_status(BASE,np.eye(3)),WALL)
        snapshot = router.evaluate(WALL)
        assert snapshot.status['reason']=='horizontal_marginals_not_enabled'
        assert not snapshot.status['horizontal_valid'] and snapshot.status['pose_valid_axes']==[]
        assert snapshot.status['depth_valid'] and snapshot.odometry is None


def test_axis_only_requires_exact_stamp_and_unknown_cov_entries():
    router = ready(horizontal_marginals=True)
    router.observe_pressure(press(),WALL)
    router.observe_odom('svin2',native(),WALL)
    router.observe_status('svin2',horizontal_status(BASE-1,np.eye(3)),WALL)
    assert router.evaluate(WALL).status['reason']=='waiting_for_matching_source_status'
    packet = horizontal_status(BASE,np.eye(3))
    packet['pose_covariance'][14] = 0.
    router.observe_status('svin2',packet,WALL)
    assert router.evaluate(WALL).status['reason']=='invalid_horizontal_covariance_schema'
    with pytest.raises(ValueError):
        horizontal_covariance(marginal_packet([[1.,2.,0.],[2.,1.,0.],[0.,0.,1.]]))
    with pytest.raises(ValueError):
        horizontal_covariance(marginal_packet(np.diag([1.,0.,2.])))
    with pytest.raises(ValueError):
        FeedbackContract('fusion',horizontal_marginals=True)


def test_horizontal_planar_twist_uses_heading_only_but_body_yaw_rate_is_exact():
    router = ready(horizontal_marginals=True)
    world_from_ned = Rotation.from_matrix(np.diag([1.,-1.,-1.]))
    world_from_anchor = world_from_ned*Rotation.from_euler('xyz',[.3,-.25,-1.2])
    base = native(quaternion=tuple(world_from_anchor.as_quat()),pose_covariance=NO_COVARIANCE,
                  twist_covariance=NO_COVARIANCE)
    cov = np.array([[.04,.008,.009],[.008,.07,-.012],[.009,-.012,.12]])
    router.observe_pressure(press(),WALL)
    router.observe_odom('svin2',base,WALL)
    router.observe_status('svin2',horizontal_status(BASE,cov),WALL)
    first = router.evaluate(WALL)
    assert first.status['horizontal_valid'] and not first.status['full_state_valid']
    assert first.status['pose_valid_axes']==first.status['twist_valid_axes']==[0,1,5]
    assert Rotation.from_quat(first.odometry.quaternion).as_euler('xyz')[2]==pytest.approx(0.,abs=1e-12)

    second = BASE+100*MS
    router.observe_clock(second,WALL+100*MS)
    yaw = -.65
    world_from_body = world_from_ned*Rotation.from_euler('xyz',[.31,.28,yaw])
    world_yaw_only = world_from_ned*Rotation.from_euler('z',yaw)
    v = world_yaw_only.apply([1.3,-.45,100.])  # Large WZ cannot leak into planar control.
    w = world_from_body.apply([70.,-80.,.23])   # XY angular components cannot contaminate body yaw rate.
    router.observe_odom('svin2',replace(base,stamp_ns=second,quaternion=tuple(world_from_body.as_quat()),
        linear_velocity=tuple(v),angular_velocity=tuple(w)),WALL+100*MS)
    router.observe_status('svin2',horizontal_status(second,cov),WALL+100*MS)
    result = router.evaluate(WALL+100*MS)
    assert result.status['source_ns']==second and result.status['depth_valid']
    assert result.odometry.linear_velocity==pytest.approx((1.3,-.45,0.))
    assert result.odometry.angular_velocity==pytest.approx((0.,0.,.23))

    pose = np.asarray(result.odometry.pose_covariance).reshape(6,6)
    twist = np.asarray(result.odometry.twist_covariance).reshape(6,6)
    Tpose = np.eye(3)
    Tpose[:2,:2] = (world_from_ned*Rotation.from_euler('z',-1.2)).inv().as_matrix()[:2,:2]
    Tpose[2,2] = -1.
    Ttwist = np.eye(3)
    Ttwist[:2,:2] = world_yaw_only.inv().as_matrix()[:2,:2]
    bounded = np.ix_(HORIZONTAL_AXES,HORIZONTAL_AXES)
    assert pose[bounded]==pytest.approx(Tpose@cov@Tpose.T)
    assert twist[bounded]==pytest.approx(Ttwist@cov@Ttwist.T)
    for i in (2,3,4):
        expected = np.zeros(6); expected[i] = -1.
        assert pose[i]==pytest.approx(expected) and twist[i]==pytest.approx(expected)


@pytest.mark.parametrize('data', [NO_COVARIANCE, (float('nan'),)*36, (1,)*35,
                                    tuple((np.eye(6)+3*np.eye(6,k=1)).ravel()),
                                    tuple((np.eye(6)+3*np.eye(6,k=1)+3*np.eye(6,k=-1)).ravel())])
def test_invalid_covariance_cannot_be_used(data):
    with pytest.raises(ValueError,match='covariance_missing_or_invalid'):
        covariance(data)


def test_current_failure_overrides_prior_valid_quality_without_depth_loss():
    route = ready()
    assert admit(route).status['horizontal_valid']
    later = BASE+100*MS
    route.observe_clock(later,WALL+100*MS)
    route.observe_odom('svin2',native(later),WALL+100*MS)
    assert route.evaluate(WALL+100*MS).status['source_ns']==BASE
    route.observe_status('svin2',status(later,False),WALL+100*MS)
    result = route.evaluate(WALL+100*MS)
    assert result.odometry is None and result.status['reason']=='estimator_reported_invalid'
    assert result.status['depth_valid']


def test_lost_svin2_forwarding_does_not_use_truth_or_break_depth():
    route = ready()
    assert admit(route).status['horizontal_valid']
    later = BASE+300*MS
    route.observe_clock(later,WALL+300*MS)
    route.observe_pressure(press(later),WALL+300*MS)
    route.forward_pressure = False
    out = route.evaluate(WALL+300*MS).status
    assert not out['horizontal_valid'] and out['reason']=='stale_source_stamp'
    assert out['depth_valid'] and not out['svin2_pressure_forwarding']
    assert out['feedback_source']=='svin2' and out['truth_comparison'] is False
    assert route.emitted_pressure(WALL+300*MS).stamp_ns==later


def test_device_pressure_failure_expires_depth_but_keeps_valid_xy_when_anchor_exists():
    route = ready()
    assert admit(route).status['horizontal_valid']
    later = BASE+300*MS
    route.observe_clock(later,WALL+300*MS)
    route.observe_odom('svin2',native(later),WALL+300*MS)
    route.observe_status('svin2',status(later),WALL+300*MS)
    result = route.evaluate(WALL+300*MS)
    assert result.status['horizontal_valid'] and not result.status['depth_valid']
    assert result.status['depth_reason']=='pressure_expired'
    assert result.status['depth_m'] is None


def test_stale_wall_clock_and_new_epoch_cannot_reuse_old_state():
    route = ready()
    valid = admit(route).status
    route.observe_clock(BASE,WALL+700*MS)  # Duplicated clock never resets watchdog.
    out = route.evaluate(WALL+700*MS)
    assert out.status['time_status']=='invalid' and out.status['reason']=='clock_wall_expired'
    assert not (out.status['horizontal_valid'] or out.status['depth_valid'])
    route.observe_clock(BASE-NS,WALL+710*MS)
    out = route.evaluate(WALL+710*MS)
    assert not out.status['horizontal_valid'] and out.status['clock_map_id']!=valid['clock_map_id']
    assert not route.pressure and not route.odometry


def test_known_provider_restart_invalidates_even_an_advancing_source_clock():
    route = ready()
    assert not route.observe_provider('odometry',b'old')
    valid = admit(route).status
    assert route.observe_provider('odometry',b'new')
    route.observe_clock(BASE+10*MS,WALL+10*MS)
    out = route.evaluate(WALL+10*MS).status
    assert out['clock_map_id']!=valid['clock_map_id']
    assert not (out['horizontal_valid'] or out['depth_valid'])


def test_causal_pressure_and_fusion_svin2_frames_are_not_guessed():
    route = ready()
    route.observe_pressure(press(BASE+5*MS),WALL)
    route.observe_odom('svin2',native(),WALL)
    route.observe_status('svin2',status(),WALL)
    assert route.evaluate(WALL).status['reason']=='waiting_for_causal_pressure_datum'
    route.observe_pressure(press(BASE-10*MS),WALL)
    assert route.evaluate(WALL).status['horizontal_valid']
    fused = ready('fusion')
    fused.observe_odom('fusion',native(),WALL)
    fused.observe_status('fusion',status(),WALL)
    assert fused.evaluate(WALL).status['reason']=='unexpected_source_frame'


def test_older_valid_quality_does_not_overwrite_newer_invalid_stamp():
    route = ready()
    assert admit(route).status['horizontal_valid']
    next_stamp = BASE+5*MS
    route.observe_clock(next_stamp,WALL+5*MS)
    route.observe_odom('svin2',native(next_stamp),WALL+5*MS)
    route.observe_status('svin2',status(next_stamp,False),WALL+5*MS)
    assert route.evaluate(WALL+5*MS).status['horizontal_valid'] is False
    assert not route.observe_status('svin2',status(next_stamp,True),WALL+6*MS)
    assert route.evaluate(WALL+6*MS).status['horizontal_valid'] is False


def test_strict_native_datum_joins_only_valid_equal_stamps_then_stays_fixed():
    route = ready(require_aligned_datum=True)
    assert admit(route).status['reason']=='waiting_for_aligned_pressure_datum'
    assert route.anchor is None
    bad = BASE+80*MS
    good = bad+100*MS
    for t,ok in [(bad,False),(good,True)]:
        wall = WALL+t-BASE
        route.observe_clock(t,wall)
        route.observe_odom('svin2',native(t),wall)
        route.observe_status('svin2',status(t,ok),wall)
        assert route.evaluate(wall).odometry is None
        route.observe_pressure(press(t,2.57),wall)
        out = route.evaluate(wall)
        if not ok:
            assert out.odometry is None and route.anchor is None
    assert out.odometry.position[2]==pytest.approx(2.57)
    assert out.status['pressure_datum_ns']==good
    t = good+5*MS
    route.observe_clock(t,WALL+185*MS)
    route.observe_odom('svin2',native(t,position=(1.,2.,2.99)),WALL+185*MS)
    route.observe_status('svin2',status(t),WALL+185*MS)
    assert route.evaluate(WALL+185*MS).odometry.position[2]==pytest.approx(2.58)
