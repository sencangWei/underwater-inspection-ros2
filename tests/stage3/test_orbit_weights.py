import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"/'native_fls'))
from orbit_audit import verify_factors
from weight_comparison import equivalent_sigma_mm, information


def test_match_information_not_mean_sigma():
    sigma=np.array([4., 8.])
    fixed=equivalent_sigma_mm(sigma)
    assert fixed != np.mean(sigma)
    assert 2/fixed**2 == pytest.approx(np.sum(sigma**-2))
    result=information(np.array([[1,4,0],[2,8,-3]]))
    assert result['sum_relative']==11.25
    assert result['downweighted']==1
    assert result['initial_huber_sum_relative']==10.125


@pytest.mark.parametrize('sigma', [[], [0], [-1], [np.nan], [np.inf]])
def test_invalid_weights(sigma):
    with pytest.raises(ValueError):
        equivalent_sigma_mm(sigma)


@pytest.mark.parametrize('configured,logged,valid', [
    (None,'',True), ('4579',' sigma_m=0.004579',True),
    ('4579',' sigma_m=0.012',False), ('4579','',False)])
def test_fixed_sigma_audit(tmp_path,configured,logged,valid):
    for arm in ('on','off'):
        (tmp_path/arm).mkdir()
    (tmp_path/'off/native.log').write_text('')
    env={} if configured is None else {'B0_FLS_FIXED_UM':configured}
    (tmp_path/'on/command.json').write_text(json.dumps({'env':env}))
    (tmp_path/'on/native.log').write_text(
        '[B0_ORBIT_FIT] sectors=28 frame_ns=1 radius=0.75\n'
        '[B0_ORBIT_FACTOR] frame_ns=5 end_ns=3 p0=2 p1=4 distance=1 initial_sigma=0'+logged+'\n')
    args=(tmp_path,{2:1.,4:1.},[1,5],[110,115],0,6)
    if valid:
        assert verify_factors(*args)['task_factors']==1
    else:
        with pytest.raises(ValueError, match='uncertainty'):
            verify_factors(*args)
