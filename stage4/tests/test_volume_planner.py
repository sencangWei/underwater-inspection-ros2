from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from import_octomap_leaves import load_leaves, load_native_binary_leaves
from volume_planner import CertifiedSpace, FixedDepthSpace, FREE, OCCUPIED, UNKNOWN, Volume


def test_unknown_is_not_a_route_or_an_endpoint():
    cells = np.full((14,14,14),FREE)
    start,goal = (.35,.65,.65),(1.05,.65,.65)
    full = CertifiedSpace(Volume(cells,(0,0,0),.1,'local_ned'),.12)
    assert full.plan(start,goal)
    cells[6,:,:] = UNKNOWN
    blocked = CertifiedSpace(Volume(cells,(0,0,0),.1,'local_ned'),.12)
    assert not blocked.edge_free(start,goal)
    assert blocked.plan(start,goal)==[]
    assert blocked.plan((.65,.65,.65),goal)==[]


def test_route_respects_3d_clearance_between_samples():
    cells = np.full((22,12,18),FREE)
    cells[10:12,:,4:8] = OCCUPIED
    space = CertifiedSpace(Volume(cells,(0,0,0),.1,'local_ned'),.17)
    start,goal = (.45,.55,.55),(1.75,.55,.55)
    assert not space.plan(start,goal,fixed_depth=True)
    path=space.plan(start,goal)
    assert path[-1]==goal
    assert any(point[2]>.8 for point in path)
    assert all(space.edge_free(a,b) for a,b in zip(path,path[1:]))


def test_fixed_depth_certificate_cannot_route_through_an_unknown_corner():
    volume=Volume(np.full((26,26,8),FREE),(0,0,0),.1,'local_ned')
    grid=np.full((26,26),FREE)
    grid[12:14,5:17]=UNKNOWN
    grid[12:14,10:15]=OCCUPIED
    space=FixedDepthSpace(volume,grid,.15)
    a,b=(.55,1.15,.45),(1.95,1.15,.45)
    assert space.contains(a) and space.contains(b)
    assert not space.edge_free(a,b)
    assert space.edge_free((.55,2.05,.45),(1.95,2.05,.45))


def test_native_leaf_expansion_preserves_unknown_and_flips_axes(tmp_path):
    leaves=tmp_path/'leaves.csv'
    leaves.write_text('x_m,y_m,z_m,size_m,occupied\n.2,.2,.2,.2,0\n.45,.15,.15,.1,1\n')
    actual=load_leaves(leaves,.1,'stage3_map')
    assert actual.voxels.shape==(4,2,2)
    assert np.allclose(actual.origin,[.1,-.3,-.3])
    assert np.count_nonzero(actual.voxels==FREE)==8
    assert np.count_nonzero(actual.voxels==OCCUPIED)==1
    assert np.count_nonzero(actual.voxels==UNKNOWN)==7
    assert actual.voxels[actual.index((.45,-.15,-.15))]==OCCUPIED
    assert actual.voxels[actual.index((.35,-.15,-.15))]==UNKNOWN
    file=tmp_path/'volume.npz'
    actual.write(file,'test observed leaves')
    assert np.array_equal(actual.voxels,Volume.read(file).voxels)


def test_octree_lattice_is_not_assumed_if_invalid(tmp_path):
    leaves=tmp_path/'leaves.csv'
    leaves.write_text('x_m,y_m,z_m,size_m,occupied\n.26,.15,.15,.1,0\n')
    with pytest.raises(ValueError,match='align'):
        load_leaves(leaves,.1,'stage3_map')


@pytest.mark.parametrize('pair',[
    ['.15,.15,.15,.1,0','.15,.15,.15,.1,1'],
    ['.1,.1,.1,.2,0','.15,.15,.15,.1,1'],
    ['.15,.15,.15,.1,1','.1,.1,.1,.2,0'],
    ['.1,.1,.1,.2,0','.2,.2,.2,.4,1'],
])
def test_octree_leaf_overlap_stays_rejected_when_batching_lattice_checks(tmp_path,pair):
    leaves=tmp_path/'leaves.csv'
    leaves.write_text('x_m,y_m,z_m,size_m,occupied\n'+'\n'.join(pair)+'\n')
    with pytest.raises(ValueError,match='overlap'):
        load_leaves(leaves,.1,'stage3_map')


def test_native_binary_handoff_matches_csv_and_rejects_truncation(tmp_path):
    csv=tmp_path/'leaves.csv'
    csv.write_text('x_m,y_m,z_m,size_m,occupied\n.2,.2,.2,.2,0\n.45,.15,.15,.1,1\n')
    binary=tmp_path/'leaves.bin'
    rows=np.array([[.2,.2,.2,.2,0.],[.45,.15,.15,.1,1.]])
    encoded=rows.tobytes()
    binary.write_bytes(encoded)
    a,b=load_leaves(csv,.1,'stage3_map'),load_native_binary_leaves(binary,.1,'stage3_map')
    np.testing.assert_array_equal(a.origin,b.origin)
    np.testing.assert_array_equal(a.voxels,b.voxels)
    binary.write_bytes(encoded[:-1])
    with pytest.raises(ValueError,match='incomplete'):
        load_native_binary_leaves(binary,.1,'stage3_map')
    rows[1,4]=2.
    binary.write_bytes(rows.tobytes())
    with pytest.raises(ValueError,match='invalid'):
        load_native_binary_leaves(binary,.1,'stage3_map')


@pytest.mark.parametrize('blocked', [UNKNOWN, OCCUPIED])
def test_endpoint_clearance_uses_actual_closed_voxel_boxes(blocked):
    from volume_planner import EndpointSpace
    cells = np.full((35, 30, 30), FREE)
    cells[5, :, :] = blocked
    cert = EndpointSpace(Volume(cells, (0, 0, 0), .1, 'local_ned'), .55)
    start = (1.16, 1.5, 1.5)
    goal = (2.3, 1.5, 1.5)
    assert not cert.grid.contains(start)
    assert cert.contains(start)
    assert cert.plan(start, goal)
    assert not cert.contains((1.15, 1.5, 1.5))
    assert not cert.contains((2.95, 1.5, 1.5))
    assert not cert.edge_free((1.14, 1.5, 1.5), goal)


def test_endpoint_connector_never_skips_interior_blocker():
    from volume_planner import EndpointSpace
    cells = np.full((35, 30, 30), FREE)
    cells[17, :, :] = UNKNOWN
    cert = EndpointSpace(Volume(cells, (0, 0, 0), .1, 'local_ned'), .55)
    a, b = (.86, 1., 1.), (2.65, 2., 2.)
    assert cert.contains(a) and cert.contains(b)
    assert not cert.edge_free(a, b)
    assert not cert.plan(a, b)


def test_lazy_endpoint_rechecks_swept_volume_before_building_grid():
    from volume_planner import EndpointSpace
    cells = np.full((36, 27, 25), FREE)
    a, b = (.85, 1.25, 1.25), (2.65, 1.25, 1.25)
    for state in (FREE, UNKNOWN, OCCUPIED):
        cells[17, 17, 12] = state
        volume = Volume(cells, (0, 0, 0), .1, 'local_ned')
        lazy = EndpointSpace(volume, .55, lazy=True)
        eager = EndpointSpace(volume, .55)
        assert lazy.edge_free(a, b) == eager.edge_free(a, b) == (state == FREE)
        if state == FREE:
            assert lazy._grid is None
        assert np.array_equal(lazy.safe, eager.safe)
        assert not lazy.edge_free(a, (.1, 1.25, 1.25))


def test_lazy_recheck_matches_eager_for_oblique_segments():
    from volume_planner import EndpointSpace
    rng = np.random.default_rng(31)
    cells = np.full((32, 32, 32), FREE)
    cells[14, 9:22, 15:19] = UNKNOWN
    cells[24, 14:26, 8:20] = OCCUPIED
    volume = Volume(cells, (-1., -1., -1.), .1, 'local_ned')
    eager = EndpointSpace(volume, .28)
    for a, b in rng.uniform(-.8, 2., size=(64, 2, 3)):
        lazy = EndpointSpace(volume, .28, lazy=True)
        assert lazy.edge_free(a, b) == eager.edge_free(a, b)
