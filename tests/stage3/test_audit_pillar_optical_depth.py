import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_pillar_optical_depth import audit_regions


def test_audit_uses_visible_front_surface_not_far_side_or_out_of_height_intersection():
    rays = np.array([[1.,0.,0.],[1.,.55,0.],[1.,.75,0.],[-1.,0.,0.],[1.,0.,3.]])
    depth, regions = audit_regions(rays,np.array([-2.,0.,2.5]),np.array([0.,0.,2.5]),1.,(1.,4.))
    assert np.isclose(depth[0],1.)
    assert regions['center'].tolist() == [True,False,False,False,False]
    assert regions['rim'].tolist() == [False,True,False,False,False]
