from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from build_b0_projection_prefilter import patch_header, patch_source


def test_screen_preserves_descriptor_metric_and_exact_verification():
    src = ('#include <limits>\n  /// temporarily store all projections\n'
           '    const float dist = static_cast<float>(specificDescriptorDistance(a,b));\n'
           '    if (dist < distanceThreshold_) { if (verifyMatch(indexA, indexB)) return dist; }\n')
    out = patch_header(src)
    assert out.index('projectionBox_.empty()') < out.index('specificDescriptorDistance')
    assert 'verifyMatch(indexA, indexB)' in out
    assert 'specificDescriptorDistance(a,b)' in out
    gate = patch_source('\n}\n\n// What is the size of list A?')
    assert 'matchingType_==Match3D2D' in gate
    assert 'determinant<=1.e-4*width*width' in gate
    assert '4.01*(U(0,0)+maxVariance)' in gate
    with pytest.raises(ValueError):
        patch_source('changed native signature')


def test_necessary_projection_box_contains_points_accepted_by_exact_ellipse():
    rng = np.random.default_rng(75)
    for _ in range(400):
        A = rng.normal(size=(2,2))
        U = A @ A.T + .03*np.eye(2)
        max_noise = rng.random()
        S = U + max_noise*rng.random()*np.eye(2)
        direction = rng.normal(size=2)
        direction *= rng.uniform(0.,1.999999)/np.linalg.norm(direction)
        err = np.linalg.cholesky(S) @ direction
        assert err @ np.linalg.solve(S,err)<4.
        assert np.all(np.abs(err)<np.sqrt(4.01*(np.diag(U)+max_noise))+1e-6)
