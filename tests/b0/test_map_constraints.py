import numpy as np
import pytest

from b0.localization.echo_pose_graph import EchoPoseGraphConfig
from experiments.probes.b0_map_constraints import echo_ok, visual_ok


CFG = EchoPoseGraphConfig(
    loop_max_translation_correction_m=0.30,
    loop_max_rotation_correction_rad=0.15,
)


@pytest.mark.parametrize("support, delta_m, expected", [
    (26, 3.727, False),  # M2, keyframes 318 and 176
    (25, 3.39, False),
    (64, 0.60, False),
    (11, 0.01, False),
    (65, 0.02, True),
    (40, 0.27, True),
])
def test_unique_support_and_relative_displacement(support, delta_m, expected):
    raw = np.array([1., 2., 0.])
    assert echo_ok(support, raw + [0., delta_m, 0.], raw, CFG) is expected


def test_yaw_innovation_wraps():
    raw = np.array([0., 0., np.pi - 0.02])
    assert echo_ok(55, np.array([0., 0., -np.pi + 0.02]), raw, CFG)
    assert not echo_ok(55, np.zeros(3), raw, CFG)


@pytest.mark.parametrize("kind", [1, 2])
def test_visual_link_compares_signed_displacement(kind):
    assert not visual_ok(kind, -0.345, 2.107)
    assert not visual_ok(kind, 2.1, -2.1)
    assert visual_ok(kind, 2.15, 2.1)
    assert visual_ok(kind, -2.15, -2.1)


def test_planar_user_link_and_odometry_are_excluded():
    assert visual_ok(4, 0., 2.1)
    assert visual_ok(0, 0., 2.1)
