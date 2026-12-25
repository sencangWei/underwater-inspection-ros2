from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from contour_multiview_reference import reference as prior_reference
from live_opti_acoustic_box_loop import (
    BOX_CENTER, BOX_HALF_WIDTH, ENTRY_END_S, LOWER_END_S, LOWER_START_S,
    MAIN_PILLAR, RADIUS_M, RECOVERY_DEADLINE_S, SIDE_PILLAR, TASK_SECONDS,
    UPPER_END_S, UPPER_START_S, reference, within_corridor,
)


def samples(anchor, start, stop):
    return np.stack([reference(anchor,t) for t in np.linspace(start,stop,701)])


def test_both_laps_close_face_the_box_and_visit_every_quadrant():
    # A nonzero yaw catches failure to apply the complete startup transform.
    anchor = np.array([4., -2., 2.5, .41])
    c, s = np.cos(anchor[3]), np.sin(anchor[3])
    center = anchor[:2]+np.array([[c,-s],[s,c]])@BOX_CENTER
    for start,stop,depth in ((UPPER_START_S,UPPER_END_S,2.1),(LOWER_START_S,LOWER_END_S,4.0)):
        poses = samples(anchor,start,stop)
        offset = poses[:,:2]-center
        ang = np.unwrap(np.arctan2(offset[:,1],offset[:,0]))
        assert np.isclose(ang[-1]-ang[0],2*np.pi)
        assert not np.any(np.diff(ang)<-1e-12)
        assert np.allclose(poses[-1,:3],poses[0,:3])
        assert np.allclose(poses[:,2],depth)
        assert np.allclose(np.linalg.norm(offset,axis=1),RADIUS_M)
        assert np.allclose(np.c_[np.cos(poses[:,3]),np.sin(poses[:,3])], -offset/RADIUS_M)
        assert all(within_corridor(anchor,p) for p in poses)
        assert np.linalg.norm(np.diff(poses[:,:2],axis=0),axis=1).max()/.1 < .17


def test_unchanged_entry_smooth_join_and_stationary_depth_transition():
    anchor = np.array([-5.15,0.,2.5,0.])
    assert all(np.array_equal(reference(anchor,t),prior_reference(anchor,t)) for t in np.linspace(0.,ENTRY_END_S,150))
    for t in (ENTRY_END_S,UPPER_START_S,UPPER_END_S,LOWER_START_S,LOWER_END_S,TASK_SECONDS):
        before, at, after = (reference(anchor,t+d) for d in (-.001,0,.001))
        assert np.linalg.norm(before-at) < 1e-6
        assert np.linalg.norm(after-at) < 1e-6
    transfer = samples(anchor,UPPER_END_S,LOWER_START_S)
    assert np.allclose(transfer[:, :2],transfer[0, :2])
    assert np.allclose(transfer[:, 3],transfer[0, 3])
    assert np.all(np.diff(transfer[:,2])>=0.)
    assert RECOVERY_DEADLINE_S > TASK_SECONDS > LOWER_END_S


def test_nominal_body_and_vertical_fls_clear_box_and_both_pillars():
    anchor = np.array([-5.15,0.,2.5,0.])
    poses = samples(anchor,0.,TASK_SECONDS)
    assert all(within_corridor(anchor,p) for p in poses)
    # Conservative horizontal distance to the actual square (not its centre).
    def distance_to_box(points):
        return np.linalg.norm(np.maximum(0.,np.abs(points-anchor[:2]-BOX_CENTER)-BOX_HALF_WIDTH),axis=1)

    assert distance_to_box(poses[:,:2]).min() > .85
    assert np.linalg.norm(poses[:,:2]-anchor[:2]-MAIN_PILLAR,axis=1).min() > 1.43
    assert np.linalg.norm(poses[:,:2]-anchor[:2]-SIDE_PILLAR,axis=1).min() > 3.
    lap = samples(anchor, UPPER_START_S, UPPER_END_S)
    mount_xy = lap[:,:2]+.24*np.c_[np.cos(lap[:,3]),np.sin(lap[:,3])]
    assert distance_to_box(mount_xy).min() > .60
    # The lowest reference strip in the FLS range fits the deep fan at all azimuths.
    deepest_angle = np.arctan2(5.75-(4.0+.04), distance_to_box(mount_xy).min())
    assert deepest_angle < np.deg2rad(75.)
    for local in (BOX_CENTER, MAIN_PILLAR, SIDE_PILLAR):
        assert not within_corridor(anchor,np.r_[anchor[:2]+local,4.,0.])
    assert not within_corridor(anchor,np.r_[lap[0,:2],4.9,0.])
