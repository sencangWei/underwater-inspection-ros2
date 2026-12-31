import numpy as np
import pytest

from b0.localization.echo_pose_graph import (
    EchoKeyframe,
    EchoPoseGraphConfig,
    LoopClosure,
    compose_pose,
    invert_pose,
)
from b0.localization.rtab_loop_link import (
    RTAB_USER_CLOSURE_TYPE,
    build_rtab_loop_link,
    nearest_node,
    rtab_link_z,
    rtab_link_information,
)


def _closure(measurement_pose):
    return LoopClosure(
        target_index=0,
        source_index=1,
        measurement_pose=np.asarray(measurement_pose, dtype=float),
        inliers=40,
        inlier_fraction=0.8,
        median_residual_m=0.02,
        translation_correction_m=0.05,
        rotation_correction_rad=0.01,
        raw_distance_m=0.35,
    )


def test_nearest_rtab_node_respects_tolerance():
    stamps = [100, 200, 300]
    ids = [11, 12, 13]
    assert nearest_node(stamps, ids, 0, 100) == (11, 100)
    assert nearest_node(stamps, ids, 0, 99) is None
    assert nearest_node(stamps, ids, 160, 50) == (12, 200)
    assert nearest_node(stamps, ids, 290, 15) == (13, 300)
    assert nearest_node([], [], 100, 50) is None
    assert nearest_node(stamps, ids, 120, 50, allowed_ids={11}) == (11, 100)
    assert nearest_node(stamps, ids, 120, 50, allowed_ids={11, 13}) == (11, 100)
    assert nearest_node(stamps, ids, 120, 50, allowed_ids={13}) is None
    assert nearest_node(stamps, ids, 120, 50, allowed_ids=set()) is None


def test_rtab_link_compensates_node_timestamp_offsets():
    cfg = EchoPoseGraphConfig()
    target_kf = EchoKeyframe(0, np.zeros(3), np.empty((0, 2)))
    raw_source = np.array([0.40, -0.12, 0.24])
    source_kf = EchoKeyframe(30_000_000_000, raw_source, np.empty((0, 2)))
    # True relative pose between keyframe body frames (source into target frame).
    true_source_in_target = np.array([0.35, -0.15, 0.20])
    raw_poses = np.array([target_kf.raw_pose, raw_source])

    # RTAB node stamps differ from acoustic keyframe stamps by small raw offsets.
    source_node_raw = np.array([0.43, -0.10, 0.23])
    target_node_raw = np.array([0.01, -0.01, 0.02])
    link = build_rtab_loop_link(
        target_node_id=5,
        source_node_id=9,
        target_node_raw_pose=target_node_raw,
        source_node_raw_pose=source_node_raw,
        closure=_closure(true_source_in_target),
        keyframes=[target_kf, source_kf],
        raw_poses=raw_poses,
        config=cfg,
    )
    delta_source = compose_pose(invert_pose(source_node_raw), raw_source)
    delta_target = compose_pose(invert_pose(target_node_raw), target_kf.raw_pose)
    expected = compose_pose(
        compose_pose(delta_source, invert_pose(true_source_in_target)),
        invert_pose(delta_target))
    np.testing.assert_allclose(link.pose, expected, atol=1e-12)
    assert link.from_id == 9 and link.to_id == 5
    assert link.type == RTAB_USER_CLOSURE_TYPE == 4
    assert link.information.shape == (6, 6)
    assert np.all(np.diag(link.information) > 0.0)
    np.testing.assert_allclose(link.information, np.diag(np.diag(link.information)))

    # Without timestamp offsets, the RTAB link is the inverse of the acoustic
    # source-in-target measurement (RTAB links map to-frame into from-frame).
    plain = build_rtab_loop_link(
        target_node_id=5,
        source_node_id=9,
        target_node_raw_pose=target_kf.raw_pose,
        source_node_raw_pose=raw_source,
        closure=_closure(true_source_in_target),
        keyframes=[target_kf, source_kf],
        raw_poses=raw_poses,
        config=cfg,
    )
    np.testing.assert_allclose(plain.pose, invert_pose(true_source_in_target), atol=1e-12)


def test_rtab_link_information_is_positive_and_weak_out_of_plane():
    info = rtab_link_information(EchoPoseGraphConfig())
    diag = np.diag(info)
    assert np.all(np.isfinite(info)) and np.all(diag > 0.0)
    assert diag[0] == diag[1] > diag[2]
    assert diag[5] > 0.0


def test_rtab_link_z_uses_signed_pressure_difference_at_both_nodes():
    up = (0., 0., 1.)
    assert rtab_link_z([0.2, -0.3], -4.34, -2.37445, up) == pytest.approx(1.96555)
    assert rtab_link_z([-0.2, 0.3], -2.37445, -4.34, up) == pytest.approx(-1.96555)


def test_rtab_link_z_respects_source_tilt_without_changing_xy():
    up = np.array([0.36, 0.48, 0.8])
    xy = np.array([0.3, -0.7])
    for dz in [0., 1.96555, -1.8]:
        z = rtab_link_z(xy, -3., -3. + dz, up)
        assert up @ [*xy, z] == pytest.approx(dz)
        np.testing.assert_array_equal(xy, [0.3, -0.7])
    with pytest.raises(ValueError):
        rtab_link_z(xy, -1., -2., (1., 0., 0.))
    with pytest.raises(ValueError):
        rtab_link_z(xy, np.nan, -2., up)
