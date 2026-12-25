from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from score_b0_rtab_exports import anchor, read_cloud, surface_samples


def test_pcl_footer_does_not_enter_export_3d_scoring(tmp_path):
    path = tmp_path/'map.ply'
    path.write_text('ply\nformat ascii 1.0\nelement vertex 1\nend_header\n1 2 3 0 0 0\n9 8 7\n')
    assert read_cloud(path).tolist()==[[1.,2.,3.]]


def test_anchor_uses_earliest_matching_enabled_stamp(tmp_path):
    path = tmp_path/'poses.txt'
    path.write_text('100.100 1 2 3 0 0 0 1 9\n100.010 4 5 6 0 0 0 1 1\n')
    tick,_,xyz = anchor(path,{100_100_000_021:None,100_010_000_001:None})
    assert tick == 100_010_000_001 and xyz.tolist()==[4.,5.,6.]
    with pytest.raises(ValueError,match='admitted'):
        anchor(path,{100_110_000_000:None})


def test_dense_cylinder_reference_stays_on_true_lateral_surface():
    target=(np.array([1.,2.,3.]),(.5,2.,4.),None,None,True)
    xyz=surface_samples(target)
    assert np.allclose(np.linalg.norm(xyz[:,:2]-[1.,2.],axis=1),.5)
    assert np.min(xyz[:,2])==2. and np.max(xyz[:,2])==4.
