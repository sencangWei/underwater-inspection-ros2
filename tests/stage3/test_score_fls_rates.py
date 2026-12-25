from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
pytest.importorskip('rclpy')
from score_fls_rates import surface_score


def test_coverage_requires_real_hits_and_excludes_backside():
    points = np.array([[-.75,0,-2.02],[-.75,0,-2.02],[-.75,0,-2.07],
                       [.75,0,-2.07],[-.75,0,-5.6],[-.61,0,-3.]])
    result = surface_score(points,np.zeros(2),.75)
    assert result['points_in_window']==4
    assert result['points_within_5cm']==3
    assert result['hit_cells']==2
    assert result['coverage_percent']==pytest.approx(200/2100)
    assert result['radial_p95_cm']>5
