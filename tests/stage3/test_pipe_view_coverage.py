from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pipe_view_coverage import classify_depth_support


def test_view_diagnostic_separates_unseen_invalid_and_in_front_of_valid_depth():
    view = SimpleNamespace(center=np.zeros(3),rotation=Rotation.identity(),
                           k=(100.,100.,2.,2.),depth=np.full((5,5),2.))
    assert classify_depth_support(view,(0.,0.,1.),.12)=='outside_image'
    assert classify_depth_support(view,(1.,0.,-1.),.12)=='outside_image'
    assert classify_depth_support(view,(0.,0.,-1.),.12)=='inside_shortened_ray'
    assert classify_depth_support(view,(0.,0.,-1.80),.12)=='not_in_shortened_ray'
    view.depth[2,2] = 0.
    assert classify_depth_support(view,(0.,0.,-1.),.12)=='no_screened_disparity'
