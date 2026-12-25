from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_entry_corner_anchor as route
import live_opti_acoustic_entry_corner_transfer as transfer


def test_preaimed_route_starts_at_estimate_and_preserves_original_corridor():
    # The estimator heading need not carry the world's initial heading.
    for heading in (0., route.SEED_YAW, .4):
        anchor = np.array([-.07, .02, 2.5, heading])
        np.testing.assert_allclose(route.reference(anchor, 0.), anchor, atol=1e-12)
        ticks = np.linspace(0., route.TASK_SECONDS, 4901)
        commands = np.array([route.reference(anchor, t) for t in ticks])
        assert all(route.within_corridor(anchor, p) for p in commands)
        assert np.max(np.linalg.norm(np.diff(commands[:, :2], axis=0), axis=1)/np.diff(ticks)) < .17
        assert np.max(np.abs(np.diff(commands[:, 2]))/np.diff(ticks)) < .06
        assert np.max(np.abs(np.diff(commands[:, 3]))/np.diff(ticks)) < .15


def test_two_separate_views_revisit_interior_of_both_wall_patches():
    anchor = np.array([0., 0., 2.5, route.SEED_YAW])
    for face, (ref, query) in zip(('x', 'y'), route.PAIR_KEYS):
        axis = int(face == 'y')
        wall, lo, hi = (1.60, -3.15, -2.05) if axis == 0 else (-2.05, 1.60, 2.70)
        spans = []
        for name in (ref, query):
            poses = np.array([route.reference(anchor, t) for t in np.linspace(*route.PASSES[name], 201)])
            rays = np.column_stack((np.cos(poses[:, 3]), np.sin(poses[:, 3])))
            distance = (wall-poses[:, axis])/rays[:, axis]
            hits = poses[:, 1-axis]+distance*rays[:, 1-axis]
            assert min(distance) > .3 and max(distance) < 6.
            assert lo < min(hits) < max(hits) < hi
            spans.append((min(hits), max(hits)))
        assert min(i[1] for i in spans)-max(i[0] for i in spans) > .3


def test_spawn_override_does_not_touch_vehicle_location_or_other_bodies(tmp_path):
    path = tmp_path/'world.scn'
    path.write_text('<scenario><include file="other.scn"><arg name="rpy" value="0 0 0"/></include>'
                    '<include file="robot.scn"><arg name="vehicle_name" value="bluerov2"/>'
                    '<arg name="xyz" value="-5.15 0 2.5"/><arg name="rpy" value="0 0 0"/>'
                    '</include></scenario>')
    route.install_seed_heading(path)
    tree = ET.parse(path)
    assert tree.find("./include[@file='other.scn']/arg").attrib['value'] == '0 0 0'
    assert tree.find("./include[@file='robot.scn']/arg[@name='xyz']").attrib['value'] == '-5.15 0 2.5'
    with pytest.raises(ValueError, match='attitude'):
        route.install_seed_heading(path)


def test_transfer_retains_original_xyz_and_safety_envelope():
    anchor = np.array([.12, -.08, 2.5, .41])
    times = np.linspace(0., 49., 4901)
    prior = np.array([route.reference(anchor,t) for t in times])
    changed = np.array([transfer.reference(anchor,t) for t in times])
    np.testing.assert_allclose(changed[:,:3],prior[:,:3],rtol=0.,atol=1.e-12)
    assert transfer.within_corridor is route.within_corridor
    assert all(transfer.within_corridor(anchor, pose) for pose in changed)
    assert np.max(np.abs(np.diff(changed[:,3]))/np.diff(times)) < .15


def test_transfer_nominal_ray_keeps_x_patch_in_shared_view():
    anchor = np.array([0.,0.,2.5,route.SEED_YAW])
    supports = []
    for name in ('x_reference','x_transfer','x_station'):
        poses = np.array([transfer.reference(anchor,t) for t in np.linspace(*transfer.PASSES[name],201)])
        hits = poses[:,1]+(route.X_PATCH[0]-poses[:,0])*np.tan(poses[:,3])
        assert -3.15 < min(hits) < max(hits) < -2.05
        supports.append((min(hits),max(hits)))
    assert min(hi for _,hi in supports)-max(lo for lo,_ in supports) > .30


def test_transfer_y_lock_changes_only_the_final_view_heading():
    anchor = np.array([0.,0.,2.5,route.SEED_YAW])
    times = np.linspace(0.,49.,4901)
    base = np.array([transfer.reference(anchor,t) for t in times])
    locked = np.array([transfer.reference_y_lock(anchor,t) for t in times])
    np.testing.assert_array_equal(base[:,:3],locked[:,:3])
    np.testing.assert_array_equal(base[times<=25.],locked[times<=25.])
    assert transfer.reference_y_lock(anchor,27.)[3] > transfer.reference_y_mid(anchor,27.)[3] > transfer.reference(anchor,27.)[3]
    assert np.max(np.abs(np.diff(locked[:,3]))/np.diff(times)) < .15


def test_transfer_x_hold_changes_only_the_post_transfer_view_at_station_b():
    anchor = np.array([.12, -.08, 2.5, .41])
    times = np.linspace(0., 49., 4901)
    base = np.array([transfer.reference(anchor, t) for t in times])
    held = np.array([transfer.reference_x_hold(anchor, t) for t in times])
    np.testing.assert_array_equal(held[times <= 25.], base[times <= 25.])
    station = transfer.reference(anchor, 25.)
    np.testing.assert_array_equal(held[times >= 25., :3],
                                  np.tile(station[:3], (np.count_nonzero(times >= 25.), 1)))
    for t in (*transfer.X_HOLD_SCAN_S, transfer.TASK_SECONDS):
        np.testing.assert_array_equal(transfer.reference_x_hold(anchor, t), station)
    assert .05 < np.max(np.abs(held[times > 25., 3] - station[3])) < .053
    assert np.max(np.abs(np.diff(held[:,3])) / np.diff(times)) < .15
    assert transfer.within_corridor is route.within_corridor
    assert all(transfer.within_corridor(anchor, pose) for pose in held)
