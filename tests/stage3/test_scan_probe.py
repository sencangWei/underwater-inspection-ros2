from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from local_passage import gate, TOPICS
from dwb_shadow.scan_probe import ScanProbe, evidence, WINDOW_NS

NOW=4_000_000_000


def scene():
    state=np.zeros((40,40,40),'i1')
    return dict(origin=np.full(3,-2.),resolution=.1,state=state,
                hit_count=state.copy(),weak_hits=state.copy(),navigation_odds=state.copy())


def test_rotate_hits_and_preserve_unknown():
    grid=scene()
    grid['weak_hits'][20,14,20]=1
    assert evidence(grid,np.zeros(3),-np.pi/2)['hits']==1
    grid['state'][:]=-1
    grid['navigation_odds'][:]=-1
    before=grid['state'].copy()
    x=evidence(grid,np.zeros(3),0.)
    assert x['free']==0 and x['supported']>0
    np.testing.assert_array_equal(grid['state'],before)
    assert not evidence(grid,np.array([1.6,0.,0.]),0.)['valid']


def attempt(probe,t=NOW,x=0.,echo=None,change=None):
    pose=np.array([x,0.,0.,0.,0.,1.4])
    row=dict(frame='sweep_shadow',epoch='a',start=[x,0.,0.],stamp=t,stereo_stamp=t,
             scan_yaw=-1.4,scan=dict(side='starboard',blocked=0),
             navigation_sectors=[[2,2]]*3,probe_evidence=dict(valid=True,hits=0,free=15,supported=30))
    row.update(change or {})
    corners={k:(t,echo) for k in TOPICS}
    reason=gate(row,t,'a',pose[:3],0.,corners,yaw=1.4,scan_side='starboard')
    if reason!='SCAN':
        return reason
    return probe.decide(row,t,pose,np.zeros(6),1.4,corners)


@pytest.mark.parametrize('echo,change,reason',[
    (.25,{},'CORNER_BRAKE'),(.78,{},'PROBE_CORNER'),
    (None,dict(stamp=NOW-500_000_001),'PROBE_AGE'),
    (None,dict(stereo_stamp=NOW-1_250_000_000),'PROBE_AGE'),
    (None,dict(scan_yaw=-1.),'PROBE_SETTLE'),
    (None,dict(navigation_sectors=[[0,2]]*3),'PROBE_VISIBILITY'),
    (None,dict(probe_evidence=dict(valid=True,hits=1)),'PROBE_HIT'),
    (None,dict(probe_evidence=dict(valid=True,hits=0,free=0,supported=50)),'PROBE_VISIBILITY'),
])
def test_new_veto_retracts_go(echo,change,reason):
    probe=ScanProbe()
    assert attempt(probe)=='GO'
    assert attempt(probe,NOW+1,echo=echo,change=change)==reason
    assert attempt(probe,NOW+WINDOW_NS)=='PROBE_END'
    assert attempt(probe,NOW+WINDOW_NS+1)=='PROBE_END'


def test_displacement_budget_never_rearms():
    probe=ScanProbe()
    assert attempt(probe)=='GO'
    assert attempt(probe,NOW+1,x=.06)=='PROBE_END'
    assert attempt(probe,NOW+2)=='PROBE_END'


def test_terminal_braking_impulse_is_bounded_for_persistent_low_speed_bias():
    from dwb_shadow.scan_probe import TerminalBrake
    brake=TerminalBrake()
    budget=brake.remaining
    force=np.array([-1.,-.4])
    velocity=np.array([.02,0.])
    samples=[brake.apply(force,velocity,.01) for _ in range(500)]
    assert sum(np.linalg.norm(x)*.01 for x in samples)==pytest.approx(budget)
    assert not samples[-1].any()
    assert np.array_equal(brake.apply(force,np.array([.04,0.]),.01),force)
