from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_fs2d_replay import SIZE, STEP, rasterize


def test_fixed_metric_axes_and_origin():
    a = rasterize(np.array([[0.,0.],[3*STEP,-2*STEP]]))
    assert a.shape == (SIZE,SIZE) and a.dtype == np.uint8
    assert a[SIZE//2,SIZE//2] == a.max()
    assert a[SIZE//2-2,SIZE//2+3] == a.max()
    b = rasterize(np.array([[0.,0.],[3*STEP,-2*STEP]]) + (STEP,0.))
    np.testing.assert_array_equal(np.roll(a,1,axis=1),b)


@pytest.mark.parametrize('points',[np.empty((0,2)),np.array([[11.,0.]])])
def test_unknown_oversized_input_not_wrapped(points):
    with pytest.raises(ValueError,match='fixed raster support'):
        rasterize(points)
