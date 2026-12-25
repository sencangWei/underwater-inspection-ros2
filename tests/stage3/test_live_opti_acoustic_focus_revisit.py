from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_focus_revisit as focus
from live_opti_acoustic_box_loop import BOX_CENTER, BOX_HALF_WIDTH, RADIUS_M, within_corridor


def test_both_depths_retrace_identical_position_and_look_direction():
    anchor = np.array([4., -2., 2.5, .41])
    ticks = np.linspace(0., focus.SWEEP_S, 201)
    paths = {}
    for level, depth in focus.LEVELS:
        first, turn = focus.PASSES[f'{level}_forward']
        go = np.array([focus.reference(anchor, first + t) for t in ticks])
        back = np.array([focus.reference(anchor, turn + t) for t in ticks])
        assert np.allclose(go, back[::-1])
        assert np.allclose(go[:, 2], anchor[2] + depth)
        assert np.linalg.norm(np.diff(go[:, :2], axis=0), axis=1).max() / .1 < .17
        c, s = np.cos(anchor[3]), np.sin(anchor[3])
        center = anchor[:2] + np.array([[c, -s], [s, c]]) @ BOX_CENTER
        offsets = go[:, :2] - center
        assert np.allclose(np.linalg.norm(offsets, axis=1), RADIUS_M)
        assert np.allclose(np.c_[np.cos(go[:, 3]), np.sin(go[:, 3])], -offsets / RADIUS_M)
        paths[level] = go
    assert np.allclose(paths['middle'][:, [0, 1, 3]], paths['lower'][:, [0, 1, 3]])
    assert np.allclose(paths['middle'][:, 2], 3.05)
    assert np.allclose(paths['lower'][:, 2], 4.0)


def test_corner_inside_each_prescribed_short_window_and_endpoints_dwell():
    for direction, (start, end) in focus.CORNER_WINDOWS_S.items():
        angle = focus.sweep_angle
        offsets = (start, end) if direction == 'forward' else (focus.SWEEP_S-end, focus.SWEEP_S-start)
        assert angle(offsets[0]) < np.pi/4 < angle(offsets[1])
    assert np.isclose(focus.sweep_angle(focus.NEAR_HOLD_S), np.deg2rad(24.))
    assert np.isclose(focus.sweep_angle(focus.SWEEP_S-focus.FAR_HOLD_S), np.deg2rad(66.))
    assert focus.sweep_angle(0.) == focus.sweep_angle(focus.NEAR_HOLD_S)
    assert focus.sweep_angle(focus.SWEEP_S) == focus.sweep_angle(focus.SWEEP_S-focus.FAR_HOLD_S)


def test_unmodified_entry_and_corridor_with_fixed_horizontal_descent():
    anchor = np.array([-5.15, 0., 2.5, 0.])
    assert focus.within_corridor is within_corridor
    for t in np.linspace(0., focus.ENTRY_END_S, 101):
        assert np.array_equal(focus.reference(anchor, t), focus.entry_reference(anchor, t))
    _, begin = focus.PASSES['middle_reverse']
    end, _ = focus.PASSES['lower_forward']
    descent = np.array([focus.reference(anchor, t) for t in np.linspace(begin, end, 121)])
    assert np.allclose(descent[:, [0, 1, 3]], descent[0, [0, 1, 3]])
    assert np.all(np.diff(descent[:, 2]) >= 0.)
    assert np.max(np.diff(descent[:, 2]) / .1) < .13
    route = np.array([focus.reference(anchor, t) for t in np.linspace(0., focus.TASK_SECONDS, 1401)])
    assert all(focus.within_corridor(anchor, pose) for pose in route)
    clearance = np.linalg.norm(np.maximum(0., np.abs(route[:, :2]-anchor[:2]-BOX_CENTER) - BOX_HALF_WIDTH), axis=1)
    assert clearance.min() > .85
    assert np.array_equal(focus.reference(anchor, focus.PASSES['lower_reverse'][1]), route[-1])
    assert focus.TASK_SECONDS == 140.
    assert focus.RECOVERY_DEADLINE_S == 195
