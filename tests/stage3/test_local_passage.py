from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from local_passage import gate, propose, TOPICS, CORNER_NS

P=[1.55,1.55,1.55]
NOW=2_000_000_000
C={key:(NOW,None) for key in TOPICS}


def query(value):
    state=np.full((40,32,32),value,'i1')
    grid=dict(state=state,measured=state==0,log_odds=state.astype(float)*0,
              frame='sweep_shadow',stamp=NOW,epoch='a',origin=np.zeros(3),resolution=.1)
    return propose(grid,P,[2.05,1.55,1.55])


def test_eligible_positive_and_corner_veto():
    p=query(0)
    assert gate(p,NOW,'a',P,.02,C)=='GO'
    for key in C:
        assert gate(p,NOW,'a',P,.02,{**C,key:(NOW,.4)})=='CORNER_BRAKE'
        assert gate(p,NOW,'a',P,.02,{**C,key:(NOW-CORNER_NS-1,None)})=='CORNER_AGE'
    assert gate(p,NOW,'a',P,.07,C)=='SPEED'
    assert gate(p,NOW+2_000_000_000,'a',P,0,C)=='MAP_AGE'
    assert gate(p,NOW,'b',P,0,C)=='FRAME_OR_EPOCH'
    assert gate(p,NOW,'a',[2.,1.,1.],0,C)=='START_MOVED'


def test_unobserved_start_cannot_use_an_exploration_path():
    p=query(-1)
    assert p['path'] and not p['strict_path']
    assert gate(p,NOW,'a',P,0,C)=='STOPPING_VOLUME'
    assert gate(p,NOW,'a',P,0,{})=='CORNER_MISSING'
    assert gate(None,NOW,'a',P,0,C)=='NO_MAP'


def test_rolling_snapshot_interior_matches_global():
    from probability_map import ProbabilityMap
    from local_passage import local_grid
    m=ProbabilityMap((0.,0.,0.),(80,80,80))
    b=np.array([3.85,4.05,4.05])
    m.observe(1,'a',b,np.array([[4.85,4.05,4.05]]),np.array([[4.75,4.05,4.05]]),sonar=True)
    m.record_center(1,'a',b)
    expected=m.snapshot()
    g=local_grid(m,b,b+[.5,0,0])
    lo=np.rint(g['origin']/.1).astype(int)+6
    hi=lo+g['state'].shape-12
    assert np.array_equal(g['state'][6:-6,6:-6,6:-6],expected[tuple(map(slice,lo,hi))])
    assert g['state'].size<expected.size
    assert propose(g,b,b+[.5,0,0])['strict_path'] is False


def test_fixed_depth_prefix_without_rear_or_distant_map():
    state=np.full((40,32,32),-1,'i1')
    state[17:24]=0
    def decision(yaw=0.,corners=C):
        grid=dict(state=state,measured=state==0,log_odds=np.zeros(state.shape),
                  frame='sweep_shadow',stamp=NOW,epoch='a',origin=np.zeros(3),resolution=.1)
        p=propose(grid,P,[2.75,1.55,1.55])
        assert not p['strict_path']
        return gate(p,NOW,'a',P,.02,corners,yaw=yaw)
    assert decision()=='GO'
    assert state[15,15,15]==-1
    assert decision(.3)=='OFF_AXIS'
    assert decision(corners={})=='CORNER_MISSING'
    state[20,15,15]=-1
    assert decision()=='FRONT_UNKNOWN'
    state[20,15,15]=1
    assert decision()=='OBSTACLE'
    state[20,15,15]=0
    state[13,15,15]=1
    assert decision()=='OBSTACLE'


def test_actual_step_detours_and_rejoins_at_fixed_depth():
    from local_passage import choose_step
    state=np.zeros((54,46,32),'i1')
    state[22,19:26,:]=1
    grid=dict(state=state,measured=state==0,log_odds=np.zeros(state.shape),
              frame='sweep_shadow',stamp=NOW,epoch='a',origin=np.zeros(3),resolution=.1)
    pos=np.array([1.55,2.25,1.55])
    goal=np.array([3.75,2.25,1.55])
    for i in range(55):
        row=propose(grid,pos,goal)
        reason=gate(row,NOW,'a',pos,0,C,yaw=0.)
        if reason=='AT_GOAL':
            break
        assert reason=='GO'
        dx,dy=choose_step(row,C,0)
        if i==0:
            assert row['forward']['reason']=='OBSTACLE' and dx==0 and dy!=0
        pos += [dx,-dy,0]
        assert not (1.74<pos[0]<2.76 and 1.38<pos[1]<3.12)
    assert np.linalg.norm(pos-goal)<.075


def test_corner_warning_selects_away_and_emergency_still_brakes():
    from local_passage import choose_step
    row=query(0)
    for key,sign in [('front_port',1),('front_starboard',-1)]:
        obs={**C,key:(NOW,.8)}
        assert gate(row,NOW,'a',P,0,obs,yaw=0.)=='GO'
        assert np.allclose(choose_step(row,obs,0),[0,sign*.1])
        assert gate(row,NOW,'a',P,0,{**C,key:(NOW,.4)},yaw=0.)=='CORNER_BRAKE'


@pytest.mark.parametrize('side',[None,'port','starboard'])
def test_pilot_translation_or_yaw_only(tmp_path,side):
    import json
    import time
    from types import SimpleNamespace
    from local_passage_pilot import configure
    pose=np.array([P[0],-P[1],-P[2],0.,0.,0.])
    vel=np.zeros(6)
    row=query(0)
    row['shift']=[0.,0.,0.]
    if side:
        (tmp_path/'config_snapshot').mkdir()
        (tmp_path/'config_snapshot/b0_scan_side').write_text(side)
        row['scan']=dict(side=side,blocked=0)
    (tmp_path/'local_plan.json').write_text(json.dumps(row))
    reports=[]
    callbacks={}
    node=SimpleNamespace(tick=NOW,health={NOW:{'clock_map_id':'a'}},
        admitted=lambda:(pose,vel,NOW),pressure=(NOW,0,time.monotonic()),
        position=SimpleNamespace(compute_control=lambda *args:(np.zeros(6),{})),
        create_subscription=lambda _,topic,cb,qos:callbacks.update({topic:cb}),
        report=lambda _,**fields:reports.append(fields))
    configure(node,tmp_path)
    from pillar_corner_ranges import MIN_M, MAX_M, STEPS
    for key,topic in TOPICS.items():
        header=SimpleNamespace(frame_id=topic.lstrip('/'),stamp=SimpleNamespace(sec=2,nanosec=0))
        msg=SimpleNamespace(header=header,range_min=MIN_M,range_max=MAX_M,
            ranges=[.8 if key=='front_port' else 2.]*(STEPS+1),intensities=[1]*(STEPS+1))
        callbacks[topic](msg)
    target=pose[[0,1,2,5]]
    tau,_=node.position.compute_control(target,pose,vel,.01)
    if side:
        assert reports[-1]['decision']=='SCAN'
        assert reports[-1]['yaw_target']==pytest.approx(.00075 if side=='starboard' else -.00075)
        assert target[3]==0 and not tau[:2].any()
    else:
        assert reports[-1]['decision']=='GO'
        assert tau[0]==0 and tau[1]>0


def test_active_scan_checks_rotating_corners_and_never_returns_go():
    from local_passage import scan_window
    state=np.full((40,40,40),-1,'i1')
    grid=dict(state=state,measured=state==0,log_odds=np.zeros(state.shape),
              origin=np.zeros(3),resolution=.1)
    row=query(0)
    def check(corners=C):
        row['scan']=scan_window(grid,np.asarray(P),'starboard')
        return gate(row,NOW,'a',P,0,corners,yaw=1.,scan_side='starboard')
    assert check()=='SCAN'
    assert row['scan']['free']==0
    assert check({**C,'aft_port':(NOW,.4)})=='CORNER_BRAKE'
    assert check({**C,'front_port':(NOW-CORNER_NS-1,None)})=='CORNER_AGE'
    state[21,15,15]=1
    assert check()=='SCAN_BLOCKED'
    state[21,15,15]=-1
    grid['measured'][21,15,15]=True
    grid['log_odds'][21,15,15]=3
    assert check()=='SCAN_BLOCKED'


@pytest.mark.parametrize('stamp',[None,NOW+1,NOW-1_250_000_001])
def test_fresh_map_cannot_reauthorize_stale_face_flow(stamp):
    row=dict(epoch='a',frame='sweep_shadow',stamp=NOW,stereo_stamp=NOW,flow_stamp=stamp)
    assert gate(row,NOW,'a',P,0.,C)=='DWB_FLOW_STALE'
