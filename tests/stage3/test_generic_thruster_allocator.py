from pathlib import Path
import math
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'build/stonefish_thruster_manager'))

from stonefish_thruster_manager.thruster_manager import (  # noqa: E402
    ThrusterManager, force_to_pwm_asymmetric, solve_box_qp,
    tam_from_robot_scn, thrust_capacity)


def test_tam_from_robot_scn_matches_bluerov_geometry():
    parsed = tam_from_robot_scn(ROOT / 'stage1/scenes/robot.scn.in')
    tam = parsed['tam']
    assert tam.shape == (6, 8)
    assert parsed['names'] == [
        'FrontRight', 'FrontLeft', 'BackRight', 'BackLeft',
        'DiveFrontRight', 'DiveFrontLeft', 'DiveBackRight', 'DiveBackLeft']
    assert parsed['right_handed'].tolist() == [True, True, False, False, True, False, False, True]
    assert np.allclose(np.linalg.norm(tam[:3], axis=0), 1.0)
    # Stonefish FD thrust: positive PWM is +X for right-handed, -X otherwise.
    assert np.allclose(tam[2, 4:], [-1, 1, 1, -1])
    # Exact back-thruster moment arm gives 0.175, not the old rounded 0.1665.
    assert abs(abs(tam[5, 2]) - 0.175) < 5e-5
    assert np.allclose(parsed['reverse_ratios'], 0.13042 / 0.167, atol=1e-6)
    assert np.allclose(parsed['max_thrusts'], 20.68, atol=0.05)


def test_generic_qp_matches_wrench_and_bounds_for_any_layout():
    rng = np.random.default_rng(7)
    # BlueROV2-like 4+4 and a fully angled 8-thruster layout.
    parsed = tam_from_robot_scn(ROOT / 'stage1/scenes/robot.scn.in')
    layouts = [(parsed['tam'], parsed['right_handed'], parsed['reverse_ratios'],
                parsed['max_thrusts'])]
    tam = np.zeros((6, 8))
    rh = np.array([i % 2 == 0 for i in range(8)])
    for i in range(8):
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        direction = axis if rh[i] else -axis
        r = rng.uniform([-0.25, -0.2, -0.12], [0.25, 0.2, 0.12])
        tam[:3, i] = direction
        tam[3:, i] = np.cross(r, direction)
    assert np.linalg.matrix_rank(tam) == 6
    layouts.append((tam, rh, np.full(8, 0.78), np.full(8, 20.0)))
    for layout_tam, layout_rh, layout_ratio, layout_max in layouts:
        mgr = ThrusterManager(tam_matrix=layout_tam)
        lb = -thrust_capacity(-np.ones(8), layout_max, layout_rh, layout_ratio)
        ub = thrust_capacity(np.ones(8), layout_max, layout_rh, layout_ratio)
        for _ in range(30):
            wrench = rng.uniform([-8, -8, -6, -1.0, -1.0, -1.0],
                                 [8, 8, 6, 1.0, 1.0, 1.0])
            forces = solve_box_qp(mgr.tam, wrench, lb, ub)
            assert np.all(forces >= lb - 1e-9)
            assert np.all(forces <= ub + 1e-9)
            assert np.linalg.norm(mgr.tam @ forces - wrench) < 1e-3
        # Saturation must still respect per-thruster bounds.
        saturated = solve_box_qp(mgr.tam, np.array([1000.0, 0, 0, 0, 0, 0]), lb, ub)
        assert np.all(saturated >= lb - 1e-9)
        assert np.all(saturated <= ub + 1e-9)


def test_asymmetric_inverse_map_reaches_requested_force():
    rh = np.array([True, True, False, False, True, False, False, True])
    ratio = 0.13042 / 0.167
    max_thrust = np.full(8, 20.68)
    forces = np.array([1.5, -2.0, 0.5, -0.7, -2.25, 2.25, 2.25, -2.25])
    pwm = force_to_pwm_asymmetric(forces, max_thrust, rh, ratio)
    actual = []
    for f, rhi, p in zip(forces, rh, pwm):
        forward = (p > 0.0) == rhi
        capacity = 20.68 * (1.0 if forward else ratio)
        actual.append(math.copysign(capacity * p * p, p))
    assert np.allclose(actual, forces, atol=1e-6)
