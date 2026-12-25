from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_pipe_ideal_depth import sampled_counts


def test_pair_diagnostic_distinguishes_no_surface_occlusion_and_missing_stereo():
    rendered = np.full((1,25),np.inf)
    stereo = np.zeros_like(rendered)
    # Pixel 0 has no surface, pixel 5 is too close, pixel 10 falls out of
    # the right image, and 15/20 can geometrically be paired.
    rendered[0,[5,10,15,20]] = [.5,2.,2.,2.]
    stereo[0,20] = 2.15
    counts, errors = sampled_counts(rendered,stereo,fb=24,w=25)
    assert counts == dict(sampled=5,no_left_surface=1,left_surface_too_near=1,
                          ideal_left_in_range=3,ideal_left_plus_right_frustum=2,
                          ideal_frustum_but_no_stereo_depth=1,both_valid=1)
    np.testing.assert_allclose(errors,[.15])
