from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from risk_route import fields, plan


def grid():
    shape=(40,30,30)
    return dict(frame='sweep_shadow',origin=np.zeros(3),resolution=.1,stamp=1,
                state=np.full(shape,-1,'i1'),measured=np.zeros(shape,bool),log_odds=np.zeros(shape))


def query(f,**kwargs):
    return plan(f,[1.05,1.55,1.55],[2.95,1.55,1.55],**kwargs)[0]


def test_unknown_is_not_executable_and_single_miss_lowers_cost():
    f=grid()
    f['measured'][12,15,15]=True
    f['log_odds'][12,15,15]=-.45
    cost,safe,*_=fields(f['state'],f['measured'],f['log_odds'],.1)
    assert cost[12,15,15]<cost[13,15,15]
    assert not safe.any()
    r=query(f)
    assert r['path'] and not r['strict_path'] and r['unknown']>0


def test_confirmed_wall_blocks_even_candidate_and_supported_free_can_pass():
    f=grid()
    f['state'][:]=0
    f['measured'][:]=True
    f['log_odds'][:]=-3
    assert query(f)['strict_path']
    f['state'][20,:,:]=1
    assert not query(f)['path']


def test_suspect_changes_candidate_only():
    f=grid()
    f['measured'][10,15,15]=True
    f['log_odds'][10,15,15]=3.6
    assert not query(f,block_suspects=True)['path']
    r=query(f)
    assert r['path'] and not r['strict_path']


def test_edge_radius_bounds_longest_step_and_voxel():
    from risk_route import edge_radius
    half = np.sqrt(3)*.05
    assert np.isclose(edge_radius(.34,.1)**2-half**2, (.34+half)**2)


def test_sparse_stereo_never_changes_executable_space():
    f=grid()
    f['dense_frames']=np.zeros_like(f['state'])
    f['raw_sonar']=np.zeros_like(f['measured'])
    f['measured'][10,15,15]=True
    f['log_odds'][10,15,15]=3.6
    r=query(f)
    assert r['path'] and not r['strict_path']
    assert not query(f,block_suspects=True)['path']


def test_weak_evidence_only_ranks_candidates():
    f=grid()
    rays=np.zeros_like(f['state'])
    hits=rays.copy()
    rays[12,15,15]=4
    hits[18,15,15]=1
    cost,safe,_,hard=fields(f['state'],f['measured'],f['log_odds'],.1,weak_rays=rays,weak_hits=hits)
    assert cost[12,15,15]<cost[15,15,15]<cost[18,15,15]
    assert not safe.any() and not hard.any()
