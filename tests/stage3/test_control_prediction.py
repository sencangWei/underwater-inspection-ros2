from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from control_prediction import ControlPrediction

T = 1_000_000_000
MS = 1_000_000
VALID = dict(full_state_valid=True,clock_map_id='clock',source_ns=T,feedback_source='svin2')
STALE = dict(VALID,full_state_valid=False,reason='stale_source_stamp',depth_valid=True)
RAW = np.zeros(6), np.array([.1,0,0,0,0,0]), T
COV = SimpleNamespace(covariance=np.eye(6)*1e-5)
ODOM = SimpleNamespace(pose=COV,twist=COV)


def model():
    m=ControlPrediction()
    for i in range(0,401,20):
        m.samples.append((T+i*MS,np.array([0.,0.,-9.81]),np.zeros(3)))
    return m


def test_predict_rebase_and_limit():
    m=model()
    assert m.predict(T+100*MS, RAW,VALID,ODOM)[0][0] == pytest.approx(.01)
    p,v,t=m.predict(T+260*MS,None,STALE,None)
    assert t==T and p[0]==pytest.approx(.026)
    assert m.predict(T+351*MS,None,STALE,None) is None
    stamp=T+300*MS
    raw=np.zeros(6),RAW[1],stamp
    p,_,t=m.predict(T+400*MS,raw,dict(VALID,source_ns=stamp),ODOM)
    assert t==stamp and p[0]==pytest.approx(.01)


@pytest.mark.parametrize('change',[dict(reason='tracking_failed'),dict(depth_valid=False),
                                    dict(clock_map_id='next'),dict(source_ns=T+MS),
                                    dict(feedback_source='truth')])
def test_does_not_bridge_other_faults(change):
    m=model()
    m.predict(T+100*MS,RAW,VALID,ODOM)
    assert m.predict(T+260*MS,None,dict(STALE,**change),None) is None
    assert m.predict(T+270*MS,None,STALE,None) is None


def test_reject_gap_uncertainty_and_bad_imu():
    m=model()
    m.predict(T+100*MS,RAW,VALID,ODOM)
    del m.samples[7]
    del m.samples[7]
    assert m.predict(T+260*MS,None,STALE,None) is None
    m=model()
    m.samples[10][1][0]=np.nan
    assert m.predict(T+240*MS,RAW,VALID,ODOM) is None
    bad=SimpleNamespace(pose=SimpleNamespace(covariance=np.eye(6)),twist=COV)
    assert model().predict(T+110*MS,RAW,VALID,bad) is None


def test_yaw_scan_holds_position_and_uses_gyro():
    m=model()
    m.yaw_scan=True
    for _,_,gyro in m.samples:
        gyro[2]=.1
    pose,velocity,stamp=m.predict(T+200*MS,RAW,VALID,ODOM)
    np.testing.assert_allclose(pose[:3],RAW[0][:3])
    assert pose[5]==pytest.approx(.02)
    assert velocity[5]==pytest.approx(.1)
    assert stamp==T


def test_pilot_uses_original_samples_for_recovery_and_does_not_predict_past_limit():
    pytest.importorskip('rclpy')
    from time import monotonic
    from control_prediction import configure_prediction
    events=[]
    node=SimpleNamespace(started=T, finished=None, loss=False, tick=T+200*MS,
                         pressure=(T+200*MS,2.5,monotonic()), health={T:VALID},
                         odom={T:ODOM},admitted=lambda: RAW if node.health[T] is VALID else None,
                         report=lambda name,**kw:events.append((name,kw)))
    def subscribe(cls,topic,cb,qos):
        cb.__self__.samples.extend(model().samples)
    node.create_subscription=subscribe
    configure_prediction(node, yaw_scan=True)
    assert node.admitted()[2]==T
    node.health[T]=STALE
    node.tick=T+280*MS
    assert node.admitted()[2]==T
    assert events[-1][1]['bridge'] is True
    assert node.health[T] is STALE
    node.tick=T+360*MS
    assert node.admitted() is None
    node.loss=True
    node.health[T]=VALID
    assert node.admitted() is RAW


def test_delayed_status_does_not_clear_trusted_anchor():
    m=model()
    assert m.predict(T+240*MS,RAW,VALID,ODOM) is not None
    # Pilot clock crossed 250 ms before the stale status callback arrived.
    assert m.predict(T+260*MS,RAW,VALID,ODOM) is not None
    assert m.predict(T+270*MS,None,STALE,None) is not None
    assert model().predict(T+260*MS,RAW,VALID,ODOM) is None


def test_200hz_buffer_spans_full_recovery_interval():
    m=ControlPrediction()
    for i in range(-40,71):
        m.samples.append((T+i*5*MS,np.array([0.,0.,-9.81]),np.zeros(3)))
    assert m.predict(T+100*MS,RAW,VALID,ODOM) is not None
    assert m.predict(T+350*MS,None,STALE,None)[0][0]==pytest.approx(.035)


def pending_odom_pilot():
    """Replay the status-before-odometry ordering observed in B0 trial 135."""
    pytest.importorskip('rclpy')
    from time import monotonic
    from control_prediction import configure_prediction
    events=[]
    node=SimpleNamespace(started=T,finished=None,loss=False,tick=T+200*MS,
                         pressure=(T+200*MS,2.5,monotonic()),health={T:VALID},
                         odom={T:ODOM},report=lambda name,**kw:events.append((name,kw)))
    def admitted():
        eligible=[stamp for stamp in node.odom if node.health[stamp].get('full_state_valid')]
        return (*RAW[:2],max(eligible)) if eligible else None
    node.admitted=admitted
    node.create_subscription=lambda cls,topic,cb,qos:cb.__self__.samples.extend(model().samples)
    configure_prediction(node)
    assert node.admitted()[2]==T
    node.tick=T+260*MS
    node.health[T]=STALE
    pending=T+115*MS
    node.health[pending]=dict(VALID,source_ns=pending,horizontal_valid=True,
                              depth_valid=True,reason='selected_source_admitted')
    return node,pending,events


def test_admitted_status_waits_for_exact_odom_without_dropping_seed():
    node,pending,events=pending_odom_pilot()
    assert node.admitted()[2]==T
    assert events[-1][1]['bridge'] and events[-1][1]['pending_odom_ns']==pending
    node.odom[pending]=ODOM
    assert node.admitted()[2]==T  # same control tick has a single estimate
    node.tick+=10*MS
    assert node.admitted()[2]==pending
    assert events[-1][1]['bridge'] is False


@pytest.mark.parametrize('change',[dict(clock_map_id='next'),dict(feedback_source='truth'),
                                   dict(depth_valid=False),dict(horizontal_valid=False),
                                   dict(full_state_valid=False),dict(source_ns=T+300*MS),
                                   dict(reason='svin2_motion_xy_velocity_uncertain')])
def test_mismatched_or_rejected_pending_status_never_bridges(change):
    node,pending,_=pending_odom_pilot()
    node.health[pending].update(change)
    assert node.admitted() is None


def test_waiting_for_odom_cannot_extend_anchor_or_resurrect_failed_state():
    node,_,_=pending_odom_pilot()
    node.tick=T+351*MS
    assert node.admitted() is None
    node,_,_=pending_odom_pilot()
    node.health[T]=dict(STALE,reason='tracking_failed')
    assert node.admitted() is None
