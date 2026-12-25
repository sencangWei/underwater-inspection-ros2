import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_acoustic_shape_holdout import (circle_distance, fit, rectangle_distance,
                                          repeat_mask, rotation, split)


def test_distances_penalize_inside_and_outside_symmetrically():
    center = np.array([3.5, .2])
    xy = center + [[.7, 0.], [1.3, 0.], [.0, .7], [.0, 1.3]]
    assert np.allclose(circle_distance([*center, 1.], xy), [-.3,.3,-.3,.3])
    assert np.allclose(rectangle_distance([*center, 1., 1., 0.], xy), [-.3,.3,-.3,.3])
    corner = np.array([center + [1.3, 1.4]])
    assert np.allclose(rectangle_distance([*center, 1., 1., 0.], corner), [.5])


def test_circle_and_box_preferred_on_their_own_synthetic_echoes():
    center = np.array([3.6, -.05])
    theta = np.linspace(0., 2*np.pi, 120, endpoint=False)
    circle = center + .71*np.column_stack((np.cos(theta),np.sin(theta)))
    corners = np.array([[-.68,-.4],[-.68,.4],[.68,.4],[.68,-.4],[-.68,-.4]])
    box = np.concatenate([np.linspace(a,b,30,endpoint=False) for a,b in zip(corners,corners[1:])])
    box = box @ rotation(.37).T + center
    for points, prefer_box in ((circle,False),(box,True)):
        c,r = fit(points[::2])
        c_err = np.median(abs(circle_distance(c,points[1::2])))
        r_err = np.median(abs(rectangle_distance(r,points[1::2])))
        target, other = (r_err,c_err) if prefer_box else (c_err,r_err)
        assert target < .002 and other > .02


def test_neighbor_sweeps_and_timestamps_are_never_shared():
    sweeps = np.repeat(np.arange(20),2)
    ticks = np.arange(40,dtype=np.int64)*1_100_000_000
    train,test = split(sweeps,ticks,1)
    assert np.all(abs(sweeps[train,None] - sweeps[test]) >= 2)
    assert np.all(abs(ticks[train,None] - ticks[test]) >= 1_000_000_000)


def test_repeat_gate_does_not_use_one_pass_or_disjoint_height():
    xy = np.array([[0.,0.],[.02,.04],[.08,0.]])
    sweep = np.array([1,2,1])
    tick = np.array([0,1_500_000_000,2_500_000_000])
    z = np.array([[-.2,.2],[-.3,.05],[.4,.55]])
    assert repeat_mask(xy,sweep,tick,z).tolist() == [True,True,False]
