from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pipe_survey_reference import (
    EARLY_KNOTS,
    EARLY_SECONDS,
    KNOTS,
    OBLIQUE_KNOTS,
    OBLIQUE_SECONDS,
    REVISIT_KNOTS,
    REVISIT_SECONDS,
    TIMING_SECONDS,
    reference,
    within_corridor,
)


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


def test_short_timing_prefix_never_enters_the_cross_pipe_zone():
    anchor = np.array([0.,0.,2.5,0.])
    assert all(reference(anchor,t,EARLY_KNOTS)[0]<.93 for t in np.linspace(0.,TIMING_SECONDS,251))
    assert reference(anchor,TIMING_SECONDS,EARLY_KNOTS)[2]>3.65


def test_revisit_observations_share_anchor_and_use_displaced_opposing_views():
    for heading in (0., .8):
        anchor = np.array([2., -3., 2.5, heading])
        c, s = np.cos(heading), np.sin(heading)
        frame = np.array([[c, s], [-s, c]])
        upstream = [reference(anchor,t,REVISIT_KNOTS) for t in (8.,14.)]
        look_back = [reference(anchor,t,REVISIT_KNOTS) for t in (61.,67.)]

        np.testing.assert_allclose(reference(anchor,0.,REVISIT_KNOTS),anchor)
        for poses, direction in ((upstream,1.),(look_back,-1.)):
            positions = np.array([frame@(p[:2]-anchor[:2]) for p in poses])
            assert all(direction*np.cos(p[3]-heading)>.9 for p in poses)
            assert abs(positions[1,1]-positions[0,1])>.35
            if direction>0:
                assert np.all(positions[:,0]<-.7)
            else:
                assert np.all(positions[:,0]>1.6)
                assert all(p[2]-anchor[2]>1.4 for p in poses)


def test_revisit_interpolation_stays_in_guard_and_crosses_below_pipe():
    for heading in (0., .8):
        anchor = np.array([2., -3., 2.5, heading])
        forward = np.array([np.cos(heading),np.sin(heading)])
        poses = [reference(anchor,t,REVISIT_KNOTS) for t in np.linspace(0.,REVISIT_SECONDS,701)]
        assert all(within_corridor(anchor,p,upstream=True) for p in poses)
        crossing = next(p for p in poses if forward@(p[:2]-anchor[:2])>=1.60)
        assert crossing[2]-anchor[2]>=1.24


def test_revisit_corridor_only_extends_the_upstream_bound():
    anchor = np.array([0.,0.,2.5,0.])
    def check(x,y,depth,*,upstream):
        return within_corridor(anchor,anchor+[x,y,depth,0.],upstream=upstream)

    assert check(-.78,0.,0.,upstream=True)
    assert not check(-.78,0.,0.,upstream=False)
    for upstream in (False,True):
        assert check(.92,0.,.99,upstream=upstream)
        assert check(.94,0.,1.01,upstream=upstream)
        for x,y,depth in ((-1.13,0.,0.), (2.55,0.,1.46), (1.,-.88,1.2), (1.,.96,1.2),
                          (0.,0.,-.46), (1.,0.,1.65), (.94,0.,.99)):
            assert not check(x,y,depth,upstream=upstream)


def test_oblique_corridor_opens_only_far_side_at_crossing_depth():
    anchor = np.zeros(4)
    pose = [1.85,2.,1.,0.]
    assert within_corridor(anchor,pose,upstream=True,oblique=True)
    assert not within_corridor(anchor,pose,upstream=True)
    assert within_corridor(anchor,[2.54,2.,1.,0.],upstream=True,oblique=True)
    for pose in ([1.84,1.,1.,0.], [1.85,1.,.99,0.], [2.,2.01,1.,0.], [2.55,1.5,1.,0.]):
        assert not within_corridor(anchor,pose,upstream=True,oblique=True)


def test_oblique_interpolation_stays_inside_its_scoped_corridor():
    for heading in (0., .8):
        anchor = np.array([2., -3., 2.5, heading])
        for t in np.linspace(0.,OBLIQUE_SECONDS,681):
            assert within_corridor(anchor,reference(anchor,t,OBLIQUE_KNOTS),upstream=True,oblique=True)


def test_oblique_stereo_stations_nominally_see_both_underpipe_probes():
    anchor = np.array([0.,0.,2.5,0.])
    stations = [reference(anchor,t,OBLIQUE_KNOTS) for t in (56.,62.)]
    assert np.linalg.norm(stations[0][:2]-stations[1][:2])>.20
    # B0's unpitched 640x480 rig has 75 degrees horizontal FOV, 0.30 m
    # forward mounting and 0.12 m stereo baseline. Test frustum, not returns.
    horizontal_slope = np.tan(np.deg2rad(75.)/2.)
    vertical_slope = horizontal_slope*480/640
    for pose in stations:
        x,y,z,yaw = pose
        assert 3.7<=z<=3.8
        forward = np.array([np.cos(yaw),np.sin(yaw)])
        right = np.array([-np.sin(yaw),np.cos(yaw)])
        for offset in (-.06,.06):
            camera = np.array([x,y])+.30*forward+offset*right
            for target in ([1.60,0.,3.70], [2.17,.24,3.70]):
                ray = np.array(target[:2])-camera
                axial = forward@ray
                assert axial>0.
                assert abs(right@ray)<axial*horizontal_slope
                assert abs(target[2]-z)<axial*vertical_slope
