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
from online_bay_tracking import (LEASE_AGE_NS,LEASE_TOPIC,MAP_TOPIC,TF_TOPIC,attach_controller,
                                certificate_hash,follow_target,interrupted_horizontal_force,known_route_advice,native_identity,
                                permitted_target)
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


@pytest.mark.parametrize('swept',[False,True])
def test_controller_holds_measured_depth_on_revocation_and_zeros_on_depth_failure(swept):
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
    attach_controller(pilot,MAX_MAP,fixed_depth=swept,swept=swept)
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
    assert commands[-1]==pytest.approx((2.5,0.,1.,0.) if swept else (7.,-7.,1.5,0.))
    native.data=array('b',[2,3,4])
    subscriptions[MAP_TOPIC](native)
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==pytest.approx((-.8 if swept else 0.,0.,1.,0.))
    assert events[-1][1]['depth_hold_m']==3.
    pilot.pressure=(pilot.tick,2.98,time.monotonic())
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==pytest.approx((-.8 if swept else 0.,0.,2.,0.))
    subscriptions[LEASE_TOPIC](standard.String(data=json.dumps(make_lease(native_payload_sha256=native_identity(native)[1]))))
    pilot.pressure=(NOW-300_000_001,3.,time.monotonic())
    pilot.tick+=10_000_000
    pilot.after_survey()
    assert commands[-1]==(0.,0.,0.,0.)
    assert events[-1][1]['reason']=='live_bay_independent_depth_unavailable'
