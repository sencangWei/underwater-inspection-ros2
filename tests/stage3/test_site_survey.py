from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from site_survey_reference import SECONDS, CURVE, corridor, reference


def test_route_and_speeds():
    samples=np.linspace(0,SECONDS,SECONDS*10+1)
    v=CURVE(samples,1)
    assert np.linalg.norm(v[:,:3],axis=1).max()<.22
    assert np.abs(v[:,3]).max()<.12
    for origin in [np.zeros(4),np.array([-5.15,.8,2.5,1.3])]:
        np.testing.assert_allclose(origin,reference(origin,0))
        assert all(corridor(origin,reference(origin,t)) for t in samples)
        np.testing.assert_allclose(reference(origin,SECONDS+10),reference(origin,SECONDS))


def test_passes_perimeter_and_inner_aisle():
    route=CURVE(np.arange(SECONDS))
    assert route[:,1].min() < -4.5 and route[:,1].max()>5.8
    assert route[:,0].min() < -1.6 and route[:,0].max()>9
    pipe=route[(route[:,1]>5.7)&(route[:,2]>1.7)]
    assert np.ptp(pipe[:,0])>9.5
    assert np.linalg.norm(route[:,:2]-[3.85,0],axis=1).min()<2.1


def test_keep_out():
    for p in ([2.15,-2.6,0],[6.15,2.5,0],[3.85,0,0],[10.45,0,0],
              [5,3.6,2.2],[1.0,0,2.45],[-3.1,0,0]):
        assert not corridor(np.zeros(4),np.array(p))
