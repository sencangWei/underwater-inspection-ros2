from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from build_t2_full_target_qr_probe import FAST_LANDMARK_LHS_ENV, patch_landmark_lhs


def test_landmark_lhs_default_off_and_generic_fallback_is_preserved():
    fallback = '''    double** parametersRaw = new double*[pars.size()];
    genericLhs(parametersRaw);
'''
    fixture = '#include <okvis/ceres/Map.hpp>\n' + fallback
    patched = patch_landmark_lhs(fixture)
    assert f'std::getenv("{FAST_LANDMARK_LHS_ENV}")' in patched
    assert "value[0] == '1' && value[1] == '\\0'" in patched
    assert 'pars[1].second->id() == parameterBlockId' in patched
    assert 'dynamic_cast<const ReprojectionError2dBase*>' in patched
    assert 'ambient[3] = {nullptr, pointAmbient, nullptr}' in patched
    assert 'minimal[3] = {nullptr, J.data(), nullptr}' in patched
    assert 'H += J.transpose() * J;' in patched
    assert patched.endswith(fallback)


def test_landmark_lhs_declines_moved_or_ambiguous_patch_boundary():
    with pytest.raises(ValueError, match='anchor'):
        patch_landmark_lhs('#include <okvis/ceres/Map.hpp>\n')
