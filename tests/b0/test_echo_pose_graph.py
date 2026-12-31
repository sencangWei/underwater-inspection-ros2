import math

import numpy as np
import pytest

from b0.contracts import SensorProfile, SonarScan
from b0.localization.echo_pose_graph import (
    EchoKeyframe,
    EchoPoseGraphConfig,
    EchoPoseGraphOnline,
    EchoScanSample,
    LoopClosure,
    build_keyframes,
    compose_pose,
    correction_within_gate,
    echo_scan_to_xy_points,
    find_loop_closures,
    invert_pose,
    match_scan_points,
    optimize_pose_graph,
    transform_points,
    voxel_downsample,
    wrap_angle,
)


def _rectangle_world():
    points = []
    for value in np.linspace(-2.0, 2.0, 41):
        points.extend(([value, -1.5], [value, 1.5], [-2.0, value], [2.0, value]))
    return np.unique(np.asarray(points, dtype=float), axis=0)


def test_se2_pose_helpers_roundtrip():
    pose = np.array([1.2, -0.7, 1.1])
    identity = compose_pose(pose, invert_pose(pose))
    np.testing.assert_allclose(identity, [0.0, 0.0, 0.0], atol=1e-12)
    points = np.array([[1.0, 0.0], [0.0, -2.0]])
    np.testing.assert_allclose(
        transform_points(compose_pose(pose, np.array([0.3, 0.2, 0.4])), points),
        transform_points(pose, transform_points([0.3, 0.2, 0.4], points)),
        atol=1e-12,
    )
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi, abs=1e-12)


def test_echo_scan_to_xy_points_gates_and_applies_mount():
    profile = SensorProfile(
        sensor_id="echo",
        sensor_type="fls",
        topic="/echo",
        frame_id="body",
        beams=3,
        mount_xyz_m=(0.2, 0.0, 0.0),
    )
    scan = SonarScan(
        sensor_id="echo",
        stamp_ns=1,
        frame_id="body",
        ranges_m=np.array([2.0, np.nan, 5.0]),
        azimuth_rad=np.array([0.0, 1.0, 0.0]),
        elevation_rad=np.zeros(3),
        intensities=np.array([50.0, 50.0, 50.0]),
        profile=profile,
    )
    config = EchoPoseGraphConfig(min_range_m=0.5, max_range_m=3.0, min_intensity=30.0)
    points = echo_scan_to_xy_points(scan, config)
    np.testing.assert_allclose(points, [[2.2, 0.0]])


def test_voxel_downsample_and_keyframe_rejects_large_jump():
    points = np.array([[0.01, 0.01], [0.02, 0.02], [1.01, 1.01], [-0.51, 0.51]])
    reduced = voxel_downsample(points, 0.5)
    assert len(reduced) == 3
    config = EchoPoseGraphConfig(
        keyframe_stride=2,
        min_points_per_keyframe=2,
        voxel_size_m=0.05,
        max_keyframe_translation_m=0.5,
        max_keyframe_yaw_rad=0.5,
    )
    samples = [
        EchoScanSample(0, np.array([0.0, 0.0, 0.0]), np.array([[1.0, 0.0], [1.1, 0.1]])),
        EchoScanSample(1, np.array([0.2, 0.0, 0.0]), np.array([[1.0, 0.0], [1.1, 0.1]])),
        EchoScanSample(2, np.array([2.0, 0.0, 0.0]), np.array([[1.0, 0.0], [1.1, 0.1]])),
        EchoScanSample(3, np.array([2.1, 0.0, 0.0]), np.array([[1.0, 0.0], [1.1, 0.1]])),
    ]
    keyframes = build_keyframes(samples, config)
    assert len(keyframes) == 2
    assert keyframes[0].stamp_ns == 0
    assert keyframes[1].stamp_ns == 2


def test_point_to_line_icp_recovers_relative_pose():
    world = _rectangle_world()
    source_pose = np.array([0.4, -0.2, 0.25])
    target_pose = np.array([0.0, 0.0, 0.0])
    source = transform_points(invert_pose(source_pose), world)
    target = transform_points(invert_pose(target_pose), world)
    expected = compose_pose(invert_pose(target_pose), source_pose)
    config = EchoPoseGraphConfig()
    result = match_scan_points(
        source, target, compose_pose(expected, np.array([0.06, -0.04, 0.05])), config)
    assert result is not None
    assert result.pose[0] == pytest.approx(expected[0], abs=0.015)
    assert result.pose[1] == pytest.approx(expected[1], abs=0.015)
    assert abs(wrap_angle(result.pose[2] - expected[2])) < 0.02
    assert result.inlier_fraction > 0.7


def test_find_loop_closures_and_optimize_pose_graph():
    world = _rectangle_world()
    config = EchoPoseGraphConfig(
        keyframe_stride=1,
        min_points_per_keyframe=10,
        icp_min_inliers=25,
        loop_radius_m=0.8,
        loop_min_time_gap_s=25.0,
        loop_max_translation_correction_m=0.12,
        loop_max_rotation_correction_rad=0.08,
    )
    true_source_pose = np.array([0.35, -0.15, 0.2])
    raw_source_pose = np.array([0.40, -0.12, 0.24])
    keyframes = [
        EchoKeyframe(0, np.array([0.0, 0.0, 0.0]), world.copy()),
        EchoKeyframe(
            30_000_000_000,
            raw_source_pose,
            transform_points(invert_pose(true_source_pose), world),
        ),
    ]
    raw_poses = np.array([[0.0, 0.0, 0.0], raw_source_pose])
    result = find_loop_closures(keyframes, raw_poses, config)
    assert result.candidate_pairs == 1
    assert result.accepted_pairs == 1
    assert len(result.closures) == 1
    closure = result.closures[0]
    assert (closure.target_index, closure.source_index) == (0, 1)
    np.testing.assert_allclose(closure.measurement_pose, true_source_pose, atol=0.02)

    graph_config = EchoPoseGraphConfig(
        odom_xy_sigma_m=0.05,
        odom_yaw_sigma_rad=0.05,
        loop_xy_sigma_m=0.02,
        loop_yaw_sigma_rad=0.02,
        use_loop_yaw=True,
    )
    no_loop = optimize_pose_graph(raw_poses, [], graph_config)
    np.testing.assert_allclose(no_loop, raw_poses, atol=1e-6)
    closed = LoopClosure(
        target_index=0,
        source_index=1,
        measurement_pose=closure.measurement_pose,
        inliers=closure.inliers,
        inlier_fraction=closure.inlier_fraction,
        median_residual_m=closure.median_residual_m,
        translation_correction_m=closure.translation_correction_m,
        rotation_correction_rad=closure.rotation_correction_rad,
        raw_distance_m=closure.raw_distance_m,
    )
    optimized = optimize_pose_graph(raw_poses, [closed], graph_config)
    relative = compose_pose(invert_pose(optimized[0]), optimized[1])
    raw_relative = compose_pose(invert_pose(raw_poses[0]), raw_poses[1])
    assert np.linalg.norm(relative[:2] - closed.measurement_pose[:2]) < 0.02
    assert np.linalg.norm(relative[:2] - closed.measurement_pose[:2]) < np.linalg.norm(
        raw_relative[:2] - closed.measurement_pose[:2])
    assert abs(wrap_angle(relative[2] - closed.measurement_pose[2])) < abs(
        wrap_angle(raw_relative[2] - closed.measurement_pose[2]))


def test_online_tracker_emits_causal_correction_and_gates_outliers():
    world = _rectangle_world()
    config = EchoPoseGraphConfig(
        keyframe_stride=1,
        min_points_per_keyframe=10,
        icp_min_inliers=25,
        loop_radius_m=0.8,
        loop_min_time_gap_s=25.0,
        loop_max_translation_correction_m=0.12,
        loop_max_rotation_correction_rad=0.08,
        odom_xy_sigma_m=0.05,
        odom_yaw_sigma_rad=0.05,
        loop_xy_sigma_m=0.02,
        loop_yaw_sigma_rad=0.02,
    )
    true_source_pose = np.array([0.35, -0.15, 0.2])
    raw_source_pose = np.array([0.40, -0.12, 0.24])
    tracker = EchoPoseGraphOnline(config)
    first = tracker.add_scan(0, np.zeros(3), world)
    assert first.keyframe_index == 0
    assert first.correction is not None
    assert first.correction.loop_count == 0
    np.testing.assert_allclose(first.correction.pose, [0.0, 0.0, 0.0])

    second = tracker.add_scan(
        30_000_000_000,
        raw_source_pose,
        transform_points(invert_pose(true_source_pose), world),
    )
    assert second.keyframe_index == 1
    assert second.new_closure is not None
    assert second.optimized is True
    assert len(tracker.closures) == 1
    assert second.correction is not None
    assert correction_within_gate(second.correction.pose, config)
    corrected = compose_pose(second.correction.pose, raw_source_pose)
    raw_error = np.linalg.norm(raw_source_pose[:2] - true_source_pose[:2])
    corrected_error = np.linalg.norm(corrected[:2] - true_source_pose[:2])
    assert corrected_error < raw_error
    assert not correction_within_gate([0.6, 0.0, 0.0], config)
    assert tracker.flush() is None


def test_online_tracker_caps_loop_candidates_per_keyframe(monkeypatch):
    world = _rectangle_world()
    config = EchoPoseGraphConfig(
        keyframe_stride=1,
        min_points_per_keyframe=10,
        loop_radius_m=0.8,
        loop_min_time_gap_s=25.0,
        max_loop_candidates_per_keyframe=2,
        icp_min_inliers=25,
    )
    import b0.localization.echo_pose_graph as module
    calls = []
    original = module._loop_closure_for_pair

    def counted(*args, **kwargs):
        calls.append(1)
        return original(*args, **kwargs)

    monkeypatch.setattr(module, "_loop_closure_for_pair", counted)
    tracker = EchoPoseGraphOnline(config)
    for i in range(5):
        tracker.add_scan(i * 30_000_000_000, np.zeros(3), world)
    # 5 stationary keyframes -> 10 raw candidates normally, capped to 2 per keyframe.
    assert tracker.candidate_pairs >= 10
    assert len(calls) <= 2 * 4


@pytest.mark.parametrize("geometry", ["repeated", "wall", "corner"])
def test_relocalization_requires_reciprocal_points_and_observable_geometry(monkeypatch, geometry):
    from b0.localization import echo_pose_graph as ep

    points = _rectangle_world()
    if geometry == "wall":
        points = np.column_stack((np.linspace(-2., 2., 100), np.zeros(100)))
    source = points
    if geometry == "repeated":
        # Many exact forward hits but only 16 distinct target points.
        source = np.repeat(points[::10], 4, axis=0)
    cfg = EchoPoseGraphConfig()
    tracker = EchoPoseGraphOnline(cfg)
    tracker._process_keyframe(EchoKeyframe(0, np.zeros(3), points))
    tracker._process_keyframe(EchoKeyframe(30_000_000_000, np.array([1.2, 1.2, 0.]), source))
    result = ep.IcpResult(np.zeros(3), len(source), 1., 0., 0., 0.)
    monkeypatch.setattr(ep, "_match_prepared", lambda *_: result)
    edge = tracker._verify_reloc_candidate(1, np.zeros(3), [0], 4.5)
    assert (edge is not None) == (geometry == "corner")


@pytest.mark.parametrize("offset", [0., 1., float("nan")])
def test_relocation_checks_trial_pose_against_unchanged_history(monkeypatch, offset):
    from b0.localization import echo_pose_graph as ep

    tracker = EchoPoseGraphOnline(EchoPoseGraphConfig(
        relocalization_enabled=True, correction_max_translation_m=4.5))
    points = _rectangle_world()
    tracker._process_keyframe(EchoKeyframe(0, np.zeros(3), points))
    raw = np.array([1.3, 1., 0.])
    edge = LoopClosure(0, 1, np.zeros(3), len(points), 1., 0., 1., 0., 1., True)
    monkeypatch.setattr(tracker, "_relocalize", lambda k: edge)
    # Moving both poses would pass a check against the trial history itself.
    trial = np.array([[offset, offset, 0.], [offset, offset, 0.]])
    monkeypatch.setattr(ep, "optimize_pose_graph", lambda *_: trial)
    result = tracker._process_keyframe(EchoKeyframe(30_000_000_000, raw, points))
    if offset == 0.:
        assert tracker.relocalizations == tracker.optimizations == 1
        assert tracker.closures == (edge,)
        np.testing.assert_allclose(result.correction.pose, -raw)
    else:
        assert tracker.relocalizations == tracker.optimizations == 0
        assert not tracker.closures and not result.optimized
        np.testing.assert_array_equal(tracker.map_poses, [np.zeros(3), raw])
        np.testing.assert_array_equal(result.correction.pose, np.zeros(3))


def test_failed_relocation_keeps_same_frame_ordinary_loop(monkeypatch):
    from b0.localization import echo_pose_graph as ep

    tracker = EchoPoseGraphOnline(EchoPoseGraphConfig(relocalization_enabled=True))
    points = _rectangle_world()
    tracker._process_keyframe(EchoKeyframe(0, np.zeros(3), points))
    ordinary = LoopClosure(0, 1, np.zeros(3), len(points), 1., 0., .1, 0., .1)
    reloc = LoopClosure(0, 1, np.zeros(3), len(points), 1., 0., 1., 0., .1, True)
    monkeypatch.setattr(ep, "_loop_closure_for_pair", lambda *a, **kw: ordinary)
    monkeypatch.setattr(tracker, "_relocalize", lambda k: reloc)
    good = np.array([[0., 0., 0.], [.02, .0, .0]])
    trials = iter([good, good + [2., 2., 0.]])
    monkeypatch.setattr(ep, "optimize_pose_graph", lambda *_: next(trials))
    result = tracker._process_keyframe(EchoKeyframe(
        30_000_000_000, np.array([.1, 0., 0.]), points))
    assert tracker.closures == (ordinary,)
    assert result.new_closure is ordinary and result.optimized
    assert result.correction.updated and result.correction.loop_count == 1
    assert tracker.relocalizations == 0 and tracker.optimizations == 1
    np.testing.assert_array_equal(tracker.map_poses, good)
    np.testing.assert_allclose(tracker.latest_correction, [-.08, 0., 0.])
