from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from sweep_wall import WallTrack, configure, MAX_STEP, MAX_SHIFT
from sonar_sweep_reference import WALL_CURVE, CURVE, SECONDS, corridor
from pillar_range_track import SweepObserver


def prime(wall):
    for i,x in enumerate(np.linspace(.6,-.6,21)):
        wall.observe(37+i*.25, i*250_000_000, np.array([x,2.]))


def test_reacquire_only_stable_normal():
    w=WallTrack()
    prime(w)
    for i in range(20):
        before=w.shift.copy()
        w.observe(50+i*.25,(i+60)*250_000_000,np.array([.35,1.89]))
        assert np.linalg.norm(w.shift-before)<=MAX_STEP+1e-9
    np.testing.assert_allclose(w.shift,[0,.11],atol=1e-4)
    valid=w.shift.copy()
    for i,p in enumerate([[1,2],[0,1.3],[0,2.05],[0,1.9],[0,1.8]]):
        w.observe(57+i*.25,(i+88)*250_000_000,np.array(p))
    np.testing.assert_array_equal(w.shift,valid)
    assert w.rejected==3


def test_bad_seed_and_absent_pings():
    for count,span in [(8,.8),(35,.1)]:
        w=WallTrack()
        for i,x in enumerate(np.linspace(-span,span,count)):
            w.observe(35+i*.25,i,np.array([x,2]))
        w.observe(52,50,np.array([0,1.9]))
        assert w.normal is None
    obs=SweepObserver(WallTrack())
    for i in range(250):
        assert not obs.predict(30+i*.25,i,np.zeros((0,3))).any()


def test_guarded_route_keeps_wall_and_rejoins_orbits():
    t=np.arange(0,SECONDS,.05)
    speed=WALL_CURVE(t,1)
    assert np.linalg.norm(speed[:,:3],axis=1).max()<.20
    assert abs(speed[:,3]).max()<.12
    assert all(corridor(np.zeros(4),p) for p in WALL_CURVE(t))
    x,y,_,yaw=WALL_CURVE(np.arange(50,61,.1)).T
    assert np.max(abs(x+(-2.05-y)/np.tan(yaw)-2.15))<.15
    np.testing.assert_allclose(WALL_CURVE(t[t>=105]),CURVE(t[t>=105]))


def test_control_sign_epoch_and_jump():
    pytest.importorskip('geometry_msgs')
    from geometry_msgs.msg import Vector3Stamped
    sub=[]
    node=SimpleNamespace(tick=10**9,health={7:{'clock_map_id':'e'}},anchor=np.zeros(4),
                         admitted=lambda:(np.zeros(6),None,7),report=lambda *a,**k:None,
                         position=SimpleNamespace(compute_control=lambda t,p,v,dt:p),
                         create_subscription=lambda typ,topic,callback,n:sub.append(callback))
    configure(node,lambda a,p:True)
    msg=Vector3Stamped()
    msg.header.frame_id='e'
    msg.header.stamp.sec=1
    msg.vector.y=.01
    sub[0](msg)
    msg.header.stamp.nanosec=10
    node.tick+=10
    msg.vector.y=MAX_SHIFT
    sub[0](msg)
    original=np.zeros(6)
    assert node.position.compute_control(None,original,None,None)[1]==-.01
    assert not original.any()
    node.health[7]['clock_map_id']='other'
    assert not node.position.compute_control(None,original,None,None).any()


def test_guarded_wall_calibration_carries_into_orbit():
    observer=SweepObserver(WallTrack())
    prime(observer.wall)
    xyz=np.column_stack([np.zeros(60),np.full(60,1.93),np.linspace(-2,-3,60)])
    for i in range(18):
        observer.predict(52+i*.25,(i+60)*250_000_000,xyz)
    correction=observer.shift.copy()
    np.testing.assert_allclose(correction,[0,.07],atol=1e-4)
    for t in (90,105,414):
        np.testing.assert_allclose(observer.predict(t,t*10**9,xyz),correction)
        np.testing.assert_allclose(observer.shift,correction)
