from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from reconstruct_stereo_surface import (
    attach_recovered_points, eligible_pair, merge_surfaces, select_keys, witness_pair_support,
)


def witness(t, pos, epoch='same'):
    return SimpleNamespace(tick=int(t*1e9),center=np.array(pos,dtype=float),epoch=epoch)


def test_allow_short_translation_only_with_mutually_distinct_witnesses():
    a,b = witness(2.,[0,0,0]),witness(3.,[.06,0,0])
    rays = np.array([[0.,0.,1.],[1.,0.,0.]])
    found = np.ones(2,dtype=bool)
    assert not eligible_pair(a,b)  # Defaults in the old strict profile stay unchanged.
    assert witness_pair_support(rays,[(a,found),(b,found)]).tolist() == [True,False]
    for wrong in (witness(2.1,[.06,0,0]),witness(3.,[.01,0,0]),witness(3.,[.06,0,0],'new')):
        assert not witness_pair_support(rays,[(a,found),(wrong,found)]).any()


def test_dense_keyframe_selection_only_changes_named_candidate():
    q = Rotation.identity()
    poses = {0:(np.zeros(3),q,'A'),
             100_000_000:(np.array([.05,0.,0.]),q,'A'),
             200_000_000:(np.array([.03,0.,0.]),q,'A'),
             420_000_000:(np.array([.08,0.,0.]),q,'A')}
    assert select_keys(poses) == [0,420_000_000]
    assert select_keys(poses,dense=True) == [0,200_000_000,420_000_000]


def test_witnesses_collinear_with_target_do_not_give_independent_geometry():
    a,b = witness(2.,[.5,0.,1.]),witness(3.,[.55,0.,.9])
    valid = np.ones(1,dtype=bool)
    assert not witness_pair_support(np.array([[0.,0.,2.]]),[(a,valid),(b,valid)])[0]


def test_recovery_cannot_move_recolor_or_mesh_existing_voxels():
    pts=np.array([[.01,.01,.01],[.08,.01,.01],[.01,.08,.01]])
    rgb=np.array([[1,2,3],[4,5,6],[7,8,9]],dtype=np.uint8)
    base=merge_surfaces(pts,rgb,np.array([3,3,3]),np.array([[0,1,2]]))
    result,n=attach_recovered_points(base,pts,np.array([[.03,.03,.03],[.20,.01,.01]]),
                                    np.array([[255,0,0],[90,91,92]],dtype=np.uint8))
    assert n==1
    assert np.array_equal(result['xyz'][:3],base['xyz'])
    assert np.array_equal(result['rgb'][:3],base['rgb'])
    assert np.array_equal(result['faces'],base['faces'])
