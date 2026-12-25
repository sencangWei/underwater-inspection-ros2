import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from native_fls.navigation import forward_goal, assess, ProbabilityMap
from probability_stream import events
from dwb_shadow.near_field import check_motion


def test_shadow_translation_not_applied(tmp_path):
    folder=tmp_path/'fls_cloud'
    folder.mkdir()
    (folder/'status.json').write_text('{"latest":42}')
    (folder/'sweep_shadow.jsonl').write_text(json.dumps(dict(stamp=42,shift=[1,-2]))+'\n')
    (folder/'42.npz').touch()
    original,=events(tmp_path,False)
    native,=events(tmp_path,False,native=True)
    np.testing.assert_array_equal(original[3],[1,-2,0])
    np.testing.assert_array_equal(native[3],[0,0,0])


def test_heading_and_unknown_routes():
    pos=np.zeros(3)
    np.testing.assert_allclose(forward_goal(pos,[0,-.9,.1]),[0,-.5,0])
    with pytest.raises(ValueError):
        forward_goal(pos,[0,0,1])
    grid=ProbabilityMap(origin=(-3.,-3.,-3.),shape=(60,60,60))
    results=assess(grid,pos,[0,1,0])
    assert results['port']['goal']==[-.5,0.,0.]
    assert results['starboard']['goal']==[.5,0.,0.]
    for result in results.values():
        assert result['path'] and not result['strict_path']
        assert result['probe']['reason']=='unknown_new'


def test_unknown_breakdown_preserves_sweep_veto():
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,measured=state!=0,
              log_odds=np.zeros_like(state),weak_hits=np.zeros_like(state),weak_rays=np.zeros_like(state))
    state[15,10,14:17]=-1
    grid['measured'][15,10,14]=True
    grid['weak_rays'][15,10,15]=1
    args=(grid,np.full(3,1.5),[0.,-1.],[0.,0.],-np.pi/2,.01)
    report={}
    result=check_motion(*args,coverage=report)
    assert result==check_motion(*args) and result['reason']=='unknown_new'
    assert report==dict(unknown=3,no_ray=1,weak_only=1,measured_pending=1)


def test_incremental_probe_preserves_obstacle_veto_and_unknown_edge():
    from dwb_shadow.incremental import probe
    pos=np.full(3,1.5)
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,measured=state==0,
              log_odds=np.zeros_like(state),weak_hits=np.zeros_like(state),weak_rays=np.zeros_like(state),
              pending_weak=state!=0,hit_count=np.zeros_like(state))
    def check():
        return probe(grid,pos,[1.,0.],[0.,0.],0.)['reason']
    assert check()=='clear'
    state[11,15,15]=-1
    assert check()=='clear' and state[11,15,15]==-1
    state[11,15,15]=1
    assert check()=='occupied'
    state[11,15,15]=0
    front=(19,15,15)
    state[front]=-1
    grid['weak_rays'][front]=10
    assert check()=='unknown_new'
    grid['log_odds'][front]=-1
    assert check()=='clear' and state[front]==-1
    grid['weak_hits'][front]=1
    grid['pending_weak'][front]=True
    assert check()=='unknown_new'
    grid['pending_weak'][front]=False
    grid['hit_count'][front]=1
    assert check()=='endpoint'
    state[front]=1
    assert check()=='occupied'


def test_replay_guard_uses_past_gyro_and_rejects_vertical_drift():
    from native_fls.audit_clearance import guard, TOPICS, CORNER_NS
    tick=10**9
    streams={k:[(tick,2.)] for k in TOPICS}
    streams['vel']=[(tick,[.02,0.,0.,0.,0.,0.])]
    streams['gyro']=[(tick,[0.,0.,0.]),(tick+1,[0.,0.,.1])]
    assert guard(streams,tick,0.)[0]=='eligible'
    assert guard(streams,tick+1,0.)[0]=='motion'
    streams['vel'][0][1][2]=.015
    assert guard(streams,tick,0.)[0]=='vertical'
    key=next(iter(TOPICS))
    streams[key]=[(tick,.2)]
    assert guard(streams,tick,0.)[0]=='corner'
    streams[key]=[(tick-CORNER_NS-1,2.)]
    assert guard(streams,tick,0.)[0]=='stale_'+key


def test_independent_margin_preserves_body_sonar_and_confirmed_obstacles():
    from dwb_shadow.incremental import probe
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,measured=state==0,
              log_odds=np.zeros_like(state),weak_hits=np.zeros_like(state),weak_rays=np.zeros_like(state),
              pending_weak=state!=0,hit_count=np.zeros_like(state),raw_sonar=state!=0,
              independent_view=state!=0)
    def check(mode=True):
        return probe(grid,np.full(3,1.5),[1.,0.],[0.,0.],0.,independent_margin=mode)['reason']
    edge=(15,19,15)
    grid['log_odds'][edge]=3
    grid['hit_count'][edge]=8
    assert check(False)=='occupied' and check()=='clear'
    for key in ('raw_sonar','independent_view'):
        grid[key][edge]=True
        assert check()=='occupied'
        grid[key][edge]=False
    state[edge]=1
    assert check()=='occupied'
    state[edge]=0
    grid['hit_count'][18,15,15]=1
    assert check()=='endpoint'


def test_reconcile_only_contradicted_optical_endpoints():
    from dwb_shadow.incremental import probe
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,measured=state==0,
              log_odds=np.zeros_like(state),weak_hits=np.zeros_like(state),weak_rays=np.zeros_like(state),
              pending_weak=state!=0,hit_count=np.zeros_like(state),raw_sonar=state!=0,
              independent_view=state!=0,near_votes=np.zeros_like(state))
    point=(19,15,15)
    grid['hit_count'][point]=1
    state[point]=-1
    def check(enabled=True):
        return probe(grid,np.full(3,1.5),[1.,0.],[0.,0.],0.,reconcile=enabled)['reason']
    grid['near_votes'][point]=3
    assert check()=='endpoint'
    grid['log_odds'][point]=-1
    assert check(False)=='endpoint' and check()=='clear'
    for key in ('raw_sonar','independent_view','pending_weak'):
        grid[key][point]=True
        assert check()=='endpoint'
        grid[key][point]=False
    grid['near_votes'][point]=1
    assert check()=='endpoint'
    assert grid['hit_count'][point]==1 and state[point]==-1


def test_preview_requires_obstacle_and_a_checked_side():
    from native_fls.audit_clearance import lateral_options
    query={'sides':{'port':{'path':[]},'starboard':{'path':[[0,0,0]]}}}
    row=dict(guard='eligible',port=dict(reconciled=dict(reason='clear')),
             starboard=dict(reconciled=dict(reason='clear')))
    def check(a=False,b=True):
        return lateral_options(query,row,dict(blocked_endpoints=[a,b]))
    assert check()==['starboard']
    assert not check(False,False) and not check(True,True)
    row['starboard']['reconciled']['reason']='unknown_new'
    assert not check()
    row['guard']='corner'
    row['starboard']['reconciled']=None
    assert not check()
