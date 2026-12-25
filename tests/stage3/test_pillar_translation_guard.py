from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pillar_translation_guard import TranslationGuard


def scan(x=.05, rank=2):
    return dict(reason='candidate', rank=rank, shift_m=[x, 0.])


def test_confirmation_cap_and_fade():
    g = TranslationGuard()
    out = [g.update(i*10**9, scan()) for i in range(10)]
    assert [r['gate'] for r in out[:3]] == ['warming', 'warming', 'confirmed']
    np.testing.assert_allclose([r['shift_m'][0] for r in out], [0,0,.005,.01,.015,.02,.025,.03,.03,.03])
    assert g.update(10*10**9, scan(rank=1))['shift_m'][0] == pytest.approx(.025)
    assert g.update(12*10**9, scan())['reason'] == 'hold'
    with pytest.raises(ValueError):
        g.update(12*10**9, scan())


@pytest.mark.parametrize('v', [.01, float('nan'), .09, -.019])
def test_reject_small_or_invalid(v):
    g = TranslationGuard()
    for i in range(4):
        assert g.update(i,scan(v))['reason']=='hold'


def test_disagreement():
    g = TranslationGuard()
    for i, v in enumerate([.04,.04,-.04]):
        out = g.update(i, scan(v))
    assert out['gate']=='inconsistent'
    assert out['reason']=='hold'
