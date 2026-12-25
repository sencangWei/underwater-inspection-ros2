from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from side_pillar_survey_reference import TASK_SECONDS, reference, within_corridor


def test_b0_side_pillar_reference_stays_clear_and_in_its_corridor():
    anchor=np.array([-5.15,0.,2.5,0.])
    route=np.stack([reference(anchor,t) for t in np.linspace(0.,TASK_SECONDS,1001)])
    assert all(within_corridor(anchor,p) for p in route)
    assert np.linalg.norm(route[:,:2]-[-1.3,0.],axis=1).min()>.75+.55
    assert np.linalg.norm(route[:,:2]-[1.,2.5],axis=1).min()>.55+.55
    assert np.max(np.abs(route[:,2]-2.5))<1e-6
    assert not within_corridor(anchor,np.array([-1.8,.8,2.5,0.]))
