from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from guarded_stereo_rays import RayGrid
from run_b0_guarded_stereo_rays import free_centers_odom, planning_volume, target_ray
from volume_planner import CertifiedSpace


def test_ned_free_voxels_score_at_original_world_points():
    grid = RayGrid((-3., 1., -7.), (2., 9., -2.))
    point = np.array([[.37, 1.43, -6.25]])
    key = grid.keys(grid.ijk(point))
    grid.free[key] = True
    volume = planning_volume(grid)
    expected = grid.xyz(key)
    assert np.allclose(free_centers_odom(volume), expected)
    ned_point = expected[0]*[1.,-1.,-1.]
    assert volume.voxels[volume.index(ned_point)] == 0


def test_reference_ray_hit_uses_optical_scale_and_finite_extent():
    dirs = np.array([[2., 0., 0.], [2., 4., 0.]])
    cyl = (np.array([3., 0., 0.]), (1., -1., 1.), None, None, True)
    box = (np.array([3., 0., 0.]), np.ones(3), None, None, False)
    for target in (cyl,box):
        assert np.allclose(target_ray(np.zeros(3),dirs,target), [1.,np.inf])
        assert np.isinf(target_ray(np.array([0.,0.,2.]),dirs,target)).all()


def test_repeated_clear_corridor_can_plan_at_project_clearance():
    grid = RayGrid((-1.,-1.8,-1.8), (5.,1.8,1.8))
    y,z = np.mgrid[-1.55:1.56:.045,-1.55:1.56:.045]
    wall = np.c_[np.full(y.size,4.02),y.ravel(),z.ravel()]
    centers = np.array([[.03,0.,0.],[.24,0.,0.]])
    ticks = np.array([0,1_000_000_000])
    limits = np.full(len(wall),.9)
    for i, center in enumerate(centers):
        accepted, keys = grid.prefixes(center,wall-center,limits,veto=grid.guard)
        assert accepted.all()
        grid.add_free(keys,i,centers,ticks,repeated=True)
        grid.add_hits(wall)
        certified = CertifiedSpace(planning_volume(grid,guarded=True),.55)
        path = certified.plan((2.1,0.,0.),(2.65,0.,0.))
        assert bool(path) == (i == 1)
        assert not certified.contains((4.35,0.,0.))
