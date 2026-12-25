from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_two_face_revisit as route
from live_opti_acoustic_box_loop import BOX_CENTER, BOX_HALF_WIDTH, within_corridor


def test_two_depths_repeat_both_looks_with_fixed_xyz_and_smooth_dither():
    anchor = np.array([4., -2., 2.5, .41])
    offsets = np.linspace(0., route.DWELL_S, 201)
    views = {}
    for name, (start, end) in route.PASSES.items():
        poses = np.array([route.reference(anchor, start+t) for t in offsets])
        assert np.allclose(poses[:, :3], poses[0, :3])
        assert end - start == route.DWELL_S == 10.
        assert poses[0, 3] == poses[-1, 3]
        signed_deg = np.rad2deg(poses[:, 3]-poses[0, 3])
        assert np.allclose([signed_deg[:101].max(), signed_deg[100:].min()],
                           [route.YAW_DITHER_DEG, -route.YAW_DITHER_DEG])
        assert np.max(np.abs(np.diff(poses[:, 3]))) / .05 < .14
        # A fully fixed reference phase precedes each scored yaw scan.
        assert np.allclose([route.reference(anchor, t) for t in np.linspace(start-route.SETTLE_S, start, 51)], poses[0])
        views[name] = poses
    for a, b in [('middle_forward','lower_reverse'), ('middle_reverse','lower_forward')]:
        assert route.FACE_BY_PASS[a] == route.FACE_BY_PASS[b]
        assert np.allclose(views[a][:, [0, 1, 3]], views[b][:, [0, 1, 3]])
        assert np.allclose(views[a][:, 2], 3.05)
        assert np.allclose(views[b][:, 2], 4.00)


def test_small_yaw_sweeps_keep_nominal_look_on_separate_walls():
    center = np.array(BOX_CENTER)
    anchor = np.array([0., 0., 2.5, 0.])
    for name, (start, end) in route.PASSES.items():
        face = route.FACE_BY_PASS[name]
        axis, sign = (1, 1) if face == 'near' else (0, -1)
        hit_tangent = []
        for t in np.linspace(start, end, 101):
            x, y, _, yaw = route.reference(anchor, t)
            p = np.array([x, y]) - center
            u = np.array([np.cos(yaw), np.sin(yaw)])
            distance = (sign*BOX_HALF_WIDTH-p[axis])/u[axis]
            assert distance > 0.
            tangent = p[1-axis]+distance*u[1-axis]
            assert abs(tangent) < BOX_HALF_WIDTH
            hit_tangent.append(tangent)
        # Pointing direction alone spans each whole lobe, not one repeated ray.
        for window in (hit_tangent[:51],hit_tangent[50:]):
            assert np.ptp(window) > .20


def test_original_entry_and_corridor_with_in_place_descent_and_bounded_motion():
    anchor = np.array([-5.15, 0., 2.5, 0.])
    assert route.within_corridor is within_corridor
    for t in np.linspace(0., route.ENTRY_END_S, 101):
        assert np.array_equal(route.reference(anchor, t), route.entry_reference(anchor, t))
    _, begin = route.PASSES['middle_reverse']
    end, _ = route.PASSES['lower_forward']
    transfer_ticks = np.linspace(begin, end, 201)
    descent = np.array([route.reference(anchor, t) for t in transfer_ticks])
    assert np.allclose(descent[:, [0, 1, 3]], descent[0, [0, 1, 3]])
    assert np.all(np.diff(descent[:, 2]) >= 0.)
    assert np.max(np.diff(descent[:, 2]) / np.diff(transfer_ticks)) < .11
    ticks = np.linspace(0., route.TASK_SECONDS, 1501)
    values = np.array([route.reference(anchor, t) for t in ticks])
    assert all(route.within_corridor(anchor, p) for p in values)
    assert np.max(np.linalg.norm(np.diff(values[ticks>=route.ENTRY_END_S, :2], axis=0), axis=1)/.1) < .17
    assert np.allclose(route.reference(anchor, route.PASSES['lower_reverse'][1]), values[-1])
    assert route.TASK_SECONDS == 150.
    assert route.RECOVERY_DEADLINE_S == 205
