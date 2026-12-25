import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from omniscan_profile_fixture import cast_profile


def test_side_profile_resolves_height_but_not_along_beam_bearing():
    output = cast_profile((0., 0., 0.), np.eye(3), [((0., 3.), .5, -1., 2.)])
    assert len(output) > 30
    np.testing.assert_allclose(output[:, 0], 0., atol=1e-14)
    # Sub-beam nearest-hit selection can displace the projected point slightly.
    np.testing.assert_allclose(output[:, 1], 2.5, atol=3e-4)
    assert output[:, 2].min() < -.5 < 1.5 < output[:, 2].max()
    assert np.all((-1. <= output[:, 2]) & (output[:, 2] <= 2.))


def test_pose_rotation_and_mount_are_applied_without_changing_return_frame():
    pose = np.array((2., 1., .2))
    mount = np.array((.1, .2, .3))
    rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    actual = cast_profile(pose, rotation, [((-1., 1.1), .5, -.5, 3.)],
                          sounder_origin_body=mount, along_deg=0.)
    # The center ray at zero elevation hits world (-.5, 1.1, .5).
    assert np.any(np.all(np.isclose(actual, [.1, 2.5, .3]), axis=1))
    world = pose + actual @ rotation.T
    np.testing.assert_allclose(world[:, 0], -.5)
    np.testing.assert_allclose(world[:, 1], 1.1)


def test_first_return_occludes_farther_surfaces_even_in_blind_zone():
    pose = (0., 0., 0.)
    near = ((0., .25), .1, -10., 10.)
    far = ((0., 3.), .5, -10., 10.)
    kwargs = dict(down_deg=0., fan_deg=10.)
    assert len(cast_profile(pose, np.eye(3), [far], **kwargs)) == 11
    assert cast_profile(pose, np.eye(3), [far, near], **kwargs).shape == (0, 3)
    output = cast_profile(pose, np.eye(3), [far, near], min_range_m=.1, **kwargs)
    np.testing.assert_allclose(output[:, 1], .15, atol=3e-5)


def test_finite_cylinder_bounds_and_caps_prevent_fake_lateral_hits():
    above_cylinder = cast_profile((0., 0., -1.), np.eye(3), [((0., 2.), .5, 0., 2.)],
                                  down_deg=20., fan_deg=20., along_deg=0.)
    assert np.any(np.isclose(above_cylinder[:, 2], 1.))
    assert np.all(above_cylinder[:, 2] >= 1.-1e-14)
    wall_extrapolation = cast_profile(
        (0., 0., -1.), np.eye(3), [((0., 2.), .5, 0., 2.)], down_deg=0., fan_deg=10.)
    assert wall_extrapolation.shape == (0, 3)


def test_empty_and_out_of_range_emit_no_points():
    params = (np.zeros(3), np.eye(3))
    assert cast_profile(*params, []).shape == (0, 3)
    assert cast_profile(*params, [((0., 10.), .5, -20., 20.)]).shape == (0, 3)
