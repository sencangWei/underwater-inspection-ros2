from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_entry_overlap as route
import live_opti_acoustic_two_face_revisit as base
from live_opti_acoustic_box_loop import BOX_CENTER, BOX_HALF_WIDTH


def test_station_scans_have_disjoint_windows_same_depth_and_nonzero_baseline():
    assert route.PASSES == {'entry_a': (11., 20.), 'entry_b': (24., 31.)}
    anchor = np.array([0., 0., 2.5, 0.])
    views = []
    for name, (start, end) in route.PASSES.items():
        samples = np.array([route.reference(anchor, t) for t in np.linspace(start, end, 201)])
        np.testing.assert_array_equal(samples[0,:3], [*route.VIEW_XY[name], anchor[2]])
        assert np.array_equal(samples[:,:3], np.broadcast_to(samples[0,:3], (201, 3)))
        assert samples[0,3] == samples[-1,3]
        diff = np.rad2deg(samples[:,3]-samples[0,3])
        assert [diff.min(), diff.max()] == pytest.approx([-9., 9.])
        settled = route.A_ARRIVAL_S if name == 'entry_a' else route.B_ARRIVAL_S
        assert np.array_equal(route.reference(anchor, settled), samples[0])
        views.append(samples[0,:3])
    assert .2 < np.linalg.norm(views[1]-views[0]) < .3


def test_nominal_rays_share_interior_of_y_positive_face():
    anchor = np.array([0., 0., 2.5, 0.])
    wall_y = BOX_CENTER[1]+BOX_HALF_WIDTH
    intervals = []
    for start, end in route.PASSES.values():
        target_x = []
        for t in np.linspace(start, end, 201):
            x, y, _, yaw = route.reference(anchor, t)
            distance = (wall_y-y)/np.sin(yaw)
            assert distance > 0.
            hit_x = x+distance*np.cos(yaw)
            assert abs(hit_x-BOX_CENTER[0]) < BOX_HALF_WIDTH-.03
            target_x.append(hit_x)
        intervals.append((min(target_x), max(target_x)))
    assert min(i[1] for i in intervals)-max(i[0] for i in intervals) > .7


def test_entry_and_return_stay_in_corridor_and_current_speed_bound():
    assert route.within_corridor is base.within_corridor
    assert route.TASK_SECONDS == 49.
    ticks = np.linspace(0., route.TASK_SECONDS, 1961)
    for anchor in (np.array([-5.15, 0., 2.5, 0.]), np.array([4., -2., 2.5, .41])):
        poses = np.array([route.reference(anchor, t) for t in ticks])
        assert all(route.within_corridor(anchor, pose) for pose in poses)
        assert np.array_equal(poses[0], base.reference(anchor, 0.))
        terminal = base.reference(anchor, 49.)
        assert np.array_equal(poses[-1], terminal)
        assert np.all(poses[ticks>=route.RETURN_END_S] == terminal)
        assert np.max(np.linalg.norm(np.diff(poses[:,:2], axis=0), axis=1)/np.diff(ticks)) < .17
        assert np.max(np.abs(np.diff(poses[:,2]))/np.diff(ticks)) < .06
        assert np.max(np.abs(np.diff(poses[:,3]))/np.diff(ticks)) < .15


@pytest.mark.parametrize('boundary', [9., 11., 20., 23., 24., 31., 45.])
def test_entry_moves_and_dither_have_continuous_velocity(boundary):
    anchor = np.array([0., 0., 2.5, 0.])
    h = 1.e-5
    before, at, after = [route.reference(anchor, t) for t in
                         (boundary-h, boundary, boundary+h)]
    assert np.max(np.abs((at-before)/h)) < 1.e-5
    assert np.max(np.abs((after-at)/h)) < 1.e-5


def test_perpendicular_variant_preserves_timing_corridor_and_wall_visibility():
    import live_opti_acoustic_entry_overlap as y
    import live_opti_acoustic_entry_overlap_x as x

    anchor=np.array([0.,0.,2.5,0.])
    assert x.PASSES==y.PASSES and x.TASK_SECONDS==y.TASK_SECONDS
    assert x.within_corridor is y.within_corridor
    assert np.array_equal(x.reference(anchor,49.),y.reference(anchor,49.))
    all_t=np.linspace(0.,49.,1961)
    expected=np.array([x.reference(anchor,t) for t in all_t])
    assert all(x.within_corridor(anchor,p) for p in expected)
    for lo,hi in x.PASSES.values():
        r=np.array([x.reference(anchor,t) for t in np.linspace(lo,hi,181)])
        hit_y=r[:,1]+(x.TARGET_XY[0]-r[:,0])*np.tan(r[:,3])
        assert np.min(hit_y)>-3.06 and np.max(hit_y)<-2.14
        assert np.ptp(hit_y)>.50


def test_patch_lock_changes_only_a_aim_and_yaw_transitions():
    import live_opti_acoustic_entry_overlap_x as original
    import live_opti_acoustic_entry_overlap_x_locked as locked

    anchor = np.array([-5.15, 0., 2.5, .41])
    ticks = np.linspace(0., 49., 4901)
    base = np.array([original.reference(anchor, t) for t in ticks])
    adjusted = np.array([locked.reference(anchor, t) for t in ticks])
    np.testing.assert_array_equal(adjusted[:, :3], base[:, :3])
    first_pass = (ticks >= locked.PASSES['entry_a'][0]) & (ticks <= locked.PASSES['entry_a'][1])
    assert np.all(adjusted[first_pass, 3] > base[first_pass, 3])
    np.testing.assert_array_equal(adjusted[ticks >= route.B_ARRIVAL_S], base[ticks >= route.B_ARRIVAL_S])
    assert all(locked.within_corridor(anchor, p) for p in adjusted)
