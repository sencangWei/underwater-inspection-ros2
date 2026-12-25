from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from guarded_native_series import explicit_rows
from guarded_stereo_rays import RayGrid, reserve_voxel_end
from reconstruct_stereo_surface import x_texture


def test_native_rows_do_not_create_unknown_or_allow_clearing_occupied():
    grid=RayGrid((0.,0.,0.),(2.,2.,2.))
    points=np.array([[.55,.55,.55],[.65,.55,.55],[1.25,.55,.55],[1.55,.55,.55]])
    occupied,guarded,free,unknown=grid.keys(grid.ijk(points))
    grid.add_hits(points[:1])
    grid.free[[occupied,guarded,free]]=True
    rows=explicit_rows(grid)
    assert np.allclose(rows[:,:3],grid.xyz(np.array([occupied,free])))
    assert rows[:,3].tolist()==[1.,0.]
    assert not grid.free[unknown]


def test_shadow_orientation_gate_rejects_compact_blob_but_not_vertical_edge():
    y,x=np.mgrid[-7:8,-7:8]
    blob=np.rint(200*np.exp(-(x*x+y*y)/3.)).astype(np.uint8)
    edge=np.where(x>=0,200,0).astype(np.uint8)
    assert x_texture(blob)[7,7]
    assert not x_texture(blob,.65)[7,7]
    assert x_texture(edge,.65)[7,7]


def test_voxel_end_margin_is_metric_for_non_unit_rays_and_cannot_create_free():
    directions=np.array([[0.,0.,1.],[1.,0.,1.],[0.,0.,1.]])
    depth=np.array([2.,2.,0.])
    shortened=reserve_voxel_end(depth,directions,step=.1)
    scale=np.linalg.norm(directions,axis=1)
    assert np.allclose(((depth-shortened)*scale)[:2],np.sqrt(3.)*.05)
    assert shortened[2]==0.
