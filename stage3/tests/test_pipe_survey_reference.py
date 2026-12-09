from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipe_survey_reference import EARLY_KNOTS, EARLY_SECONDS, KNOTS, reference, within_corridor


def test_early_pipe_survey_crosses_at_depth_inside_existing_guard():
    for heading in (0., .8):
        anchor = np.array([1., 2., 2.5, heading])
        c, s = np.cos(heading), np.sin(heading)
        poses = [reference(anchor,t,EARLY_KNOTS) for t in np.linspace(0.,EARLY_SECONDS,441)]
        assert all(within_corridor(anchor,p) for p in poses)
        def forward(p):
            return c*(p[0]-anchor[0])+s*(p[1]-anchor[1])
        crossing = next(p for p in poses if forward(p)>=1.45)
        assert crossing[2]-anchor[2]>=1.19
        assert forward(poses[-1])>2.
    assert EARLY_SECONDS<45.


def test_default_pipe_survey_reference_is_unchanged():
    anchor = np.array([0.,0.,2.5,0.])
    for t,x,y,z,yaw in KNOTS:
        assert np.allclose(reference(anchor,t),[x,y,2.5+z,yaw])
