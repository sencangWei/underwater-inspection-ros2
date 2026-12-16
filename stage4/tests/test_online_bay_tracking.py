from array import array
from dataclasses import replace
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from online_bay_tracking import (B1_FORCE_LIMIT_N,B1_INTEGRAL_LIMIT_N,CurrentTracking,
                                LEASE_AGE_NS,LEASE_TOPIC,MAP_TOPIC,TF_TOPIC,attach_controller,
                                certificate_hash,follow_target,interrupted_horizontal_force,known_route_advice,native_identity,
                                permitted_target, station_clearance)
from online_plan_handoff import LOCAL_FRAMES, LivePose


NOW=10_000_000_000
STAMP=NOW-100_000_000
NATIVE=(NOW-400_000_000,'hash',.1)
TF=certificate_hash(Rotation.identity(),np.zeros(3))
MAX_MAP=1_500_000_000
START=(1.,2.,3.)


def make_source():
    status=dict(source_ns=STAMP,sample_time_session_ns=STAMP,clock_map_id='epoch',
                frame_id=LOCAL_FRAMES[0],child_frame_id=LOCAL_FRAMES[1],feedback_source='svin2',
                truth_comparison=False,time_status='valid',full_state_valid=True,horizontal_valid=True,
                reason='selected_source_admitted')
    return LivePose(STAMP,LOCAL_FRAMES,START,status)


def make_lease(**overrides):
    return dict(dict(issued_ns=NOW,pose_source_ns=STAMP,pose_ned_m=list(START),map_source_ns=NATIVE[0],
                     native_payload_sha256=NATIVE[1],native_resolution_m=NATIVE[2],tf_sha256=TF,clock_map_id='epoch',
                     target_ned_m=[1.1,2.,3.01],goal_ned_m=[2.,2.,3.]),**overrides)


def test_known_route_stop_cannot_accelerate_with_wrong_velocity_sign():
    reverse_estimate=(0.,(-.02,.01))
    assert interrupted_horizontal_force(True,True,reverse_estimate)==(0.,0.)
    assert interrupted_horizontal_force(True,False,reverse_estimate)==pytest.approx((1.6,-.8))
    assert interrupted_horizontal_force(True,True,None)==(0.,0.)


def test_constant_current_integral_is_bounded_preserved_and_epoch_bound():
    controller=CurrentTracking()
    assert controller.valid_velocity('epoch',STAMP,[0.,0.],[0.,0.])
    for _ in range(300):
        force=controller.wrench(0.,[0.,.3],[-.3,0.],.02)
        assert np.linalg.norm(force)<=B1_FORCE_LIMIT_N+1e-10
        assert np.linalg.norm(controller.integral)<=B1_INTEGRAL_LIMIT_N+1e-10
    trained=controller.integral.copy()
    controller.pause()
    assert np.linalg.norm(trained)>25.
    assert controller.wrench(0.,[0.,0.],[0.,0.],.02)==pytest.approx(trained)
    assert not controller.valid_velocity('epoch',STAMP+400_000_000,[.04,0.],[-.1,0.])
    assert controller.valid_velocity('different',STAMP+500_000_000,[.05,0.],[0.,0.])
    assert controller.integral==pytest.approx([0.,0.])


def test_b1_static_trim_rotates_from_anchor_only_on_first_admitted_epoch():
    control=CurrentTracking([0.,-22.05])
    assert control.initialize_trim(np.pi/2) is None
    assert control.integral==pytest.approx([0.,0.])
    assert control.valid_velocity('epoch',STAMP,[0.,0.],[0.,0.])
    assert control.initialize_trim(np.pi/2)==(0.,-22.05)
    assert control.integral==pytest.approx([22.05,0.])
    assert control.wrench(np.pi/2,[0.,0.],[0.,0.],.02)==pytest.approx([0.,-22.05])
    assert control.initialize_trim(0.) is None
    assert control.valid_velocity('changed',STAMP+100_000_000,[0.,0.],[0.,0.])
    assert control.initialize_trim(np.pi/2) is None
    assert control.integral==pytest.approx([0.,0.])
    with pytest.raises(ValueError,match='integral force bound'):
        CurrentTracking([0.,-38.])


def test_station_sweep_and_command_use_the_same_tapered_limit_without_discarding_drift():
    observed=[]
    fixture=SimpleNamespace(motion_result=lambda *a,**kw: (
        observed.append((a,kw)) or SimpleNamespace(allowed=False,reason='unknown_new')))
    measured=np.array([.027,-.014,0.,0.,0.,0.])
    assert station_clearance(fixture,np.zeros(6),measured,(.02,0.,0.))=='unknown_new'
    args,kw=observed[0]
    np.testing.assert_array_equal(args[2],measured)
    assert kw['command_speed_mps']==pytest.approx(.011)
    controller=CurrentTracking()
    controller.desired=np.array([.045,0.])
    controller.wrench(0.,measured[:2],[-.011,0.],.01,station=True)
    np.testing.assert_allclose(controller.desired,[-.011,0.])

def test_geometry_does_not_shortcut_and_revokes_if_downstream_edge_is_lost():
    path=(START,(2.,2.,3.),(2.,4.,3.),(3.,4.,3.))
    assert follow_target(START,path,lambda *_: True)==pytest.approx((1.16,2.,3.))
    assert follow_target((1.95,2.,3.),path,lambda *_: True)==pytest.approx((2.,2.,3.))
    assert follow_target(START,path,lambda a,b: b!=path[-1]) is None
    assert follow_target((1.,1.79,3.),path,lambda *_: True) is None


@pytest.mark.parametrize('overrides',[{'pose_source_ns':STAMP+1},{'pose_ned_m':[1.,2.,3.001]},
    {'map_source_ns':NATIVE[0]-1},{'native_payload_sha256':'old'},{'native_resolution_m':.2},{'tf_sha256':'old'},
    {'clock_map_id':'old'},{'issued_ns':NOW-LEASE_AGE_NS-1},{'issued_ns':NOW+1},
    {'goal_ned_m':[1.,2.,float('nan')]},{'target_ned_m':[True,2.,3.]},
    {'target_ned_m':[1.17,2.,3.]}])
def test_lease_rejects_changed_identity_time_or_bad_target(overrides):
    state=make_source()
    assert permitted_target(make_lease(),NOW,state,NATIVE,TF,MAX_MAP)==((1.1,2.,3.01),(2.,2.,3.))
    assert permitted_target(make_lease(**overrides),NOW,state,NATIVE,TF,MAX_MAP) is None
    truth=replace(state,status=dict(state.status,truth_comparison=True))
    assert permitted_target(make_lease(),NOW,truth,NATIVE,TF,MAX_MAP) is None


def test_known_route_advice_is_separate_and_does_not_require_the_same_pose_as_the_planner():
    state=make_source()
    path=[list(START),[2.,2.,3.]]
    msg=make_lease(map_provenance='declared_sim_fixture',motion_source='known_nav2_route_advice',
                   known_nav2_route_ned_m=path,pose_source_ns=STAMP-123_000_000,
                   issued_ns=NOW-300_000_000)
    assert known_route_advice(msg,NOW,state,NATIVE,TF,MAX_MAP)==(path,(2.,2.,3.))
    assert permitted_target(msg,NOW,state,NATIVE,TF,MAX_MAP) is None
    assert known_route_advice(dict(msg,map_provenance='native_observation'),NOW,state,NATIVE,TF,MAX_MAP) is None
    assert known_route_advice(msg,NOW,state,NATIVE,'new_tf',MAX_MAP) is None


@pytest.mark.parametrize('swept,depth_pi,hold_trim,relative',[
    (False,False,False,False),(True,False,False,False),(False,True,False,False),
    (False,True,True,False),(False,True,True,True)])
def test_controller_holds_measured_depth_on_revocation_and_zeros_on_depth_failure(swept,depth_pi,hold_trim,relative):
    octomap=pytest.importorskip('octomap_msgs.msg')
    tf2=pytest.importorskip('tf2_msgs.msg')
    geometry=pytest.importorskip('geometry_msgs.msg')
    standard=pytest.importorskip('std_msgs.msg')
    current=make_source()
    subscriptions={}
    commands=[]
    events=[]
    pilot=SimpleNamespace(tick=NOW,finished=NOW,wall_tick=time.monotonic(),bad_clock=False,
        health={STAMP:current.status},position=SimpleNamespace(reset=lambda: None,
            compute_control=lambda *_: (np.array([9.,-8.,0.,0.,0.,2.]),{})),
        z_integral=0.,z_p=50.,z_d=20.,z_ff=1.,z_max=55.,pressure_velocity=0.,
        pressure=(STAMP,3.,time.monotonic()),admitted=lambda: (
            np.array([*START,0.,0.,0.]),np.array([.01 if swept else 0.,0.,0.,0.,0.,0.]),STAMP),
        create_subscription=lambda _,name,callback,qos: subscriptions.update({name:callback}),
        send=lambda *args: commands.append(args if args else (0.,0.,0.,0.)),
        report=lambda name,**kwargs: events.append((name,kwargs)),
        abort=lambda reason: (commands.append((0.,0.,0.,0.)),events.append(('abort',{'reason':reason}))))
    if depth_pi:
        pilot.z_integral=.2
        pilot.z_i=10.
    attach_controller(pilot,MAX_MAP,fixed_depth=swept,swept=swept,depth_pi=depth_pi,
                      hold_trim=hold_trim,relative_depth=relative)
    assert set(subscriptions)=={LEASE_TOPIC,MAP_TOPIC,TF_TOPIC}
    transform=geometry.TransformStamped()
    transform.header.stamp.sec=NATIVE[0]//1_000_000_000
    transform.header.stamp.nanosec=NATIVE[0]%1_000_000_000
    transform.header.frame_id='stage3_map'; transform.child_frame_id='stage3_odom'
    transform.transform.rotation.w=1.
    subscriptions[TF_TOPIC](tf2.TFMessage(transforms=[transform]))
    native=octomap.Octomap(id='ColorOcTree',resolution=.1,data=array('b',[1,2,3]))
    native.header.stamp=transform.header.stamp
    native.header.frame_id='stage3_map'
    digest=native_identity(native)[1]
    subscriptions[MAP_TOPIC](native)
    if swept:
        from rolling_motion import MODE
        msg=make_lease(native_payload_sha256=digest,motion_model=MODE,pose_attitude_rpy=[0.,0.,0.],
                       map_provenance='native_observation',
                       pose_twist_frd=[.01,0.,0.,0.,0.,0.])
        subscriptions[LEASE_TOPIC](standard.String(data=json.dumps(dict(msg,pose_twist_frd=[0.]*6))))
        pilot.after_survey()
        assert commands[-1]==pytest.approx((-.8,0.,1.,0.))
        pilot.tick+=10_000_000
    else:
        msg=make_lease(native_payload_sha256=digest)
    subscriptions[LEASE_TOPIC](standard.String(data=json.dumps(msg)))
    pilot.after_survey()
    trim = 2. if hold_trim else 2.002 if depth_pi else 0.
    assert commands[-1]==pytest.approx((2.5,0.,1.,0.) if swept else (7.,-7.,1.5+trim,0.))
    if hold_trim:
        pilot.pressure=(STAMP,3.06,time.monotonic())
        pilot.tick+=10_000_000
        pilot.after_survey()
        assert commands[-1][2]==pytest.approx(3.5 if relative else .5)
        pilot.pressure=(STAMP,3.11,time.monotonic())
        pilot.tick+=10_000_000
        pilot.after_survey()
        assert events[-1][1]['reason']=='independent_depth_inconsistent'
        assert commands[-1][:2]==(0.,0.)
        pilot.pressure=(STAMP,3.,time.monotonic())
        pilot.tick+=10_000_000
        pilot.after_survey()
    native.data=array('b',[2,3,4])
    subscriptions[MAP_TOPIC](native)
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==pytest.approx((-.8 if swept else 0.,0.,1.+trim,0.))
    assert events[-1][1]['depth_hold_m']==3.
    pilot.pressure=(pilot.tick,2.98,time.monotonic())
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==pytest.approx((-.8 if swept else 0.,0.,2.+trim+(.002 if depth_pi else 0.),0.))
    subscriptions[LEASE_TOPIC](standard.String(data=json.dumps(make_lease(native_payload_sha256=native_identity(native)[1]))))
    pilot.pressure=(NOW-300_000_001,3.,time.monotonic())
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==(0.,0.,0.,0.)
    assert events[-1][1]['reason']=='live_bay_independent_depth_unavailable'


def b1_test_fixture(monkeypatch,pos,trim=None):
    octomap=pytest.importorskip('octomap_msgs.msg')
    tf2=pytest.importorskip('tf2_msgs.msg')
    geometry=pytest.importorskip('geometry_msgs.msg')
    standard=pytest.importorskip('std_msgs.msg')
    stage3=Path(__file__).resolve().parents[2]/'stage3'
    monkeypatch.syspath_prepend(str(stage3))
    from flat_known_fixture import KNOWN_GOAL_NE

    commands,events,subscriptions=[],[],{}
    goal=(*KNOWN_GOAL_NE,3.)
    pose=np.array((*pos,0.,0.,0.))
    velocity=np.zeros(6)
    tick_fields=lambda t: dict(sec=t//1_000_000_000,nanosec=t%1_000_000_000)
    N=1_000_000_000
    commanded=lambda *args: commands.append(args or (0.,0.,0.,0.))
    pilot=SimpleNamespace(tick=NOW,finished=NOW,wall_tick=time.monotonic(),bad_clock=False,health={},
        anchor=np.array([0.,0.,3.,0.]),position=SimpleNamespace(reset=lambda:None,
            Kp=np.diag([45.,45.,55.,3.]),Kd=np.diag([40.,40.,50.,1.5])),z_integral=0.,
        z_p=50.,z_d=20.,z_ff=1.,z_max=55.,pressure_velocity=0.,pressure=None,loss=False,
        loss_count=0,recovery_count=0,paused_ns=0,exit_code=None,
        create_subscription=lambda _,name,callback,qos: subscriptions.update({name:callback}),
        send=commanded,report=lambda name,**kwargs:events.append((name,kwargs)),
        abort=lambda reason:pytest.fail(reason))
    def update_inputs(now,*,map_ok):
        pilot.tick=now
        pilot.wall_tick=time.monotonic()
        src=now-100_000_000
        pilot.pressure=(src,3.,time.monotonic())
        status=dict(make_source().status,source_ns=src,sample_time_session_ns=src)
        pilot.health[src]=status
        pilot.admitted=lambda: (pose.copy(),velocity.copy(),src)
        if not map_ok:
            return
        tf=geometry.TransformStamped()
        tf.header.stamp.sec,tf.header.stamp.nanosec=tick_fields(src).values()
        tf.header.frame_id='stage3_map'
        tf.child_frame_id='stage3_odom'
        tf.transform.rotation.w=1.
        subscriptions[TF_TOPIC](tf2.TFMessage(transforms=[tf]))
        msg=octomap.Octomap(id='ColorOcTree',resolution=.1,data=array('b',[1,2,3]))
        msg.header.stamp=tf.header.stamp
        msg.header.frame_id='stage3_map'
        subscriptions[MAP_TOPIC](msg)
        return msg,src

    attach_controller(pilot,1_500_000_000,timeout_s=25.,fixed_depth=True,swept=True,
                      known_fixture=True,constant_current=True,current_trim_body_n=trim)
    def set_route(now,msg,source,path):
        advice=make_lease(issued_ns=now,map_source_ns=source,native_payload_sha256=native_identity(msg)[1],
                          map_provenance='declared_sim_fixture',motion_source='known_nav2_route_advice',
                          known_nav2_route_ned_m=[list(p) for p in path],goal_ned_m=list(goal))
        subscriptions[LEASE_TOPIC](standard.String(data=json.dumps(advice)))
    return pilot,goal,pose,velocity,commands,events,update_inputs,set_route


def test_b1_station_survives_expired_route_but_not_stale_map(monkeypatch):
    pilot,goal,pose,_,commands,events,update_inputs,set_route=b1_test_fixture(monkeypatch,(2.295,.12,3.))
    N=1_000_000_000
    msg,source=update_inputs(NOW,map_ok=True)
    set_route(NOW,msg,source,(pose[:3],goal))
    pilot.after_survey()
    assert events[-1][0]=='live_bay_station_acquired'
    update_inputs(NOW+N,map_ok=True)
    pilot.after_survey()
    assert events[-1][0]=='live_bay_station_sample'
    assert events[-1][1]['hold_since_ns']==NOW+N
    assert commands[-1][0]>0
    update_inputs(NOW+3*N,map_ok=False)
    pilot.after_survey()
    assert events[-1][0]=='live_bay_tracking_stop'
    assert events[-1][1]['reason']=='station_map_missing_stale_or_unbound'
    assert commands[-1][:2]==(0.,0.)
    for tick in range(40,141):
        update_inputs(NOW+tick*N//10,map_ok=True)
        pilot.after_survey()
        if tick<140:
            assert pilot.exit_code is None
    assert pilot.exit_code==0
    assert events[-2][0]=='live_bay_goal_reached'
    assert events[-2][1]['goal_hold_ns']==10*N


def test_b1_expired_route_holds_foundation_no_new_waypoint_then_resumes(monkeypatch):
    from types import SimpleNamespace

    foundation=(.10,.0,3.)
    pilot,goal,pose,velocity,commands,events,update_inputs,set_route=b1_test_fixture(monkeypatch,foundation)
    route=(foundation,(.70,.8,3.),(1.85,.8,3.),goal)
    msg,source=update_inputs(NOW,map_ok=True)
    set_route(NOW,msg,source,route)
    pilot.after_survey()
    assert events[-1][0]=='live_bay_tracking_sample'
    assert commands[-1][0]>0

    # Fresh feedback but an expired 0.50s Nav2 suggestion. Rig moved a few
    # centimetres; it may return to exactly the last swept-safe position.
    dt=550_000_000
    pose[:2]=(.14,.02)
    velocity[:2]=(.025,.015)
    update_inputs(NOW+dt,map_ok=True)
    pilot.after_survey()
    assert events[-1][0]=='live_bay_route_hold_acquired'
    assert events[-1][1]['target_ned_m']==foundation
    assert events[-1][1]['foundation_source_ns']==source
    assert commands[-1][0]<0 and commands[-1][1]<0

    # Even after the route hold is acquired, a genuine occupancy veto or a
    # stale native map must suppress all horizontal actuation.
    from rolling_flat import RollingFlat
    with monkeypatch.context() as blocked:
        blocked.setattr(RollingFlat,'motion_result',lambda *_, **__: SimpleNamespace(allowed=False,reason='occupied'))
        update_inputs(NOW+dt+100_000_000,map_ok=True)
        pilot.after_survey()
        assert events[-1][0]=='live_bay_tracking_stop'
        assert commands[-1][:2]==(0.,0.)
    update_inputs(NOW+2_200_000_000,map_ok=False)
    pilot.after_survey()
    assert commands[-1][:2]==(0.,0.)
    assert pilot.exit_code is None

    # A new matching Nav2 lease is required to resume progress.
    now=NOW+2_300_000_000
    msg,src=update_inputs(now,map_ok=True)
    set_route(now,msg,src,route)
    pilot.after_survey()
    assert any(n=='live_bay_route_hold_released' and f['reason']=='fresh_nav2_advice' for n,f in events)
    assert events[-1][0]=='live_bay_tracking_sample'


def test_b1_trim_is_not_applied_before_valid_clearance_and_pose(monkeypatch):
    origin=(.10,.0,3.)
    pilot,goal,pose,_,commands,events,update_inputs,set_route=b1_test_fixture(
        monkeypatch,origin,trim=[0.,-22.05])
    route=(origin,(.70,.8,3.),(1.85,.8,3.),goal)
    msg,source=update_inputs(NOW,map_ok=True)
    set_route(NOW,msg,source,route)
    pose[3]=.19
    pilot.after_survey()
    assert commands[-1][:2]==(0.,0.)
    assert not any(name=='b1_planar_trim_initialized' for name,_ in events)
    pose[3]=0.
    update_inputs(NOW+100_000_000,map_ok=True)
    pilot.after_survey()
    assert commands[-1][1]<-15.
    initialized=[event for name,event in events if name=='b1_planar_trim_initialized']
    assert len(initialized)==1
    assert initialized[0]['initial_integral_ne_n']==pytest.approx([0.,-22.05])
    update_inputs(NOW+200_000_000,map_ok=True)
    pilot.admitted=lambda:None
    pilot.after_survey()
    assert commands[-1][:2]==(0.,0.)


def test_adjacent_preview_requires_clear_shortcut_and_rejoin():
    current=(0.,0.,0.)
    turn=(0.,0.,.06)
    goal=(1.,0.,.06)
    path=(current,turn,goal)
    assert follow_target(current,path,lambda a,b:True)==turn
    result=follow_target(current,path,lambda a,b:True,preview_turn=True)
    assert result==pytest.approx((.1,0.,.06))
    for forbidden in ((current,result),(result,goal)):
        assert follow_target(current,path,lambda a,b:(a,b)!=forbidden,preview_turn=True)==turn


@pytest.mark.parametrize('change,reason', [
    ({'issued_ns':NOW-LEASE_AGE_NS-1},'lease_time'),
    ({'map_source_ns':NATIVE[0]-1},'native_map'),
    ({'tf_sha256':'old'},'transform'),
    ({'pose_source_ns':STAMP-1},'pose_pair'),
    ({'target_ned_m':[True,2.,3.]},'malformed_target'),
    ({'target_ned_m':[1.17,2.,3.]},'lookahead'),
])
def test_target_decision_reports_binding_without_allowing_motion(change,reason):
    from online_bay_tracking import target_decision
    assert target_decision(make_lease(**change),NOW,make_source(),NATIVE,TF,MAX_MAP)==(None,reason)


def test_bay_velocity_wrench_frame_limit_damping_and_vertical_leg():
    from online_bay_tracking import bay_velocity_wrench
    assert bay_velocity_wrench(np.pi/2,[0,0],[.16,0])==pytest.approx([0.,-7.])
    assert bay_velocity_wrench(0,[0,0],[0,0])==pytest.approx([0.,0.])
    assert bay_velocity_wrench(0,[.03,0],[.01,0])[0]<0
    assert np.linalg.norm(bay_velocity_wrench(0,[0,0],[.1,.1]))==pytest.approx(7.)
