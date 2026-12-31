"""Offline 2D Echo keyframe scan matching and SE(2) pose graph.

This module is pure localization core: NumPy/SciPy plus the stable
``b0.contracts.SonarScan`` observation contract.  It reads no ROS topics, bags,
simulator images, or truth data.  The replay/validation entry point lives in
``experiments/replays/echo_pose_graph_replay.py``.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import atan2, cos, radians, sin
from typing import Sequence

import numpy as np
from scipy.sparse import coo_matrix, eye
from scipy.sparse.linalg import spsolve
from scipy.spatial import cKDTree

from b0.contracts import SonarScan


@dataclass(frozen=True, slots=True)
class EchoPoseGraphConfig:
    """Parameters for Echo point extraction, keyframes, matching and graph."""

    keyframe_stride: int = 5
    min_range_m: float = 0.7
    max_range_m: float = 10.0
    min_intensity: float = 30.0
    min_points_per_keyframe: int = 20
    min_sample_points: int = 8
    voxel_size_m: float = 0.03
    max_keyframe_translation_m: float = 0.8
    max_keyframe_yaw_rad: float = 0.5

    normals_neighbors: int = 7
    normals_radius_m: float = 0.25
    normals_planarity_ratio: float = 0.3

    icp_gate_m: float = 0.30
    icp_iterations: int = 20
    icp_huber_delta_m: float = 0.03
    icp_max_step_m: float = 0.2
    icp_max_yaw_step_rad: float = 0.08
    icp_verify_gate_m: float = 0.18
    icp_min_inliers: int = 25
    icp_min_inlier_fraction: float = 0.30
    icp_max_median_residual_m: float = 0.07

    loop_radius_m: float = 0.8
    loop_min_time_gap_s: float = 25.0
    loop_max_yaw_diff_rad: float = radians(75.0)
    max_loop_candidates_per_keyframe: int = 0
    loop_max_translation_correction_m: float = 0.12
    loop_max_rotation_correction_rad: float = 0.08
    loop_min_inlier_fraction: float = 0.50
    loop_max_median_residual_m: float = 0.045

    odom_xy_sigma_m: float = 0.005
    odom_yaw_sigma_rad: float = 0.0005
    loop_xy_sigma_m: float = 0.10
    loop_yaw_sigma_rad: float = 0.04
    use_loop_yaw: bool = False
    huber_soft_threshold: float = 1.5
    huber_reject_threshold: float = 10.0
    graph_iterations: int = 25
    correction_max_translation_m: float = 0.5
    correction_max_rotation_rad: float = 0.25

    # Global relocalization: align a new keyframe against the persistent
    # Echo map built from older keyframes (not just raw-odometry neighbours),
    # verify with wide-gate ICP and add a strong loop edge that can pull a
    # drifted / jumped estimate back onto the map.
    relocalization_enabled: bool = False
    reloc_search_radius_m: float = 2.5
    reloc_search_step_m: float = 0.20
    reloc_search_yaw_rad: float = radians(25.0)
    reloc_search_yaw_step_rad: float = radians(5.0)
    reloc_wide_radius_m: float = 4.5
    reloc_wide_step_m: float = 0.40
    reloc_wide_yaw_step_rad: float = radians(10.0)
    reloc_refine_radius_m: float = 0.0
    reloc_refine_step_m: float = 0.10
    reloc_refine_yaw_rad: float = 0.0
    reloc_refine_yaw_step_rad: float = radians(2.5)
    reloc_min_time_gap_s: float = 15.0
    reloc_min_old_keyframes: int = 5
    reloc_map_voxel_m: float = 0.05
    reloc_grid_cell_m: float = 0.05
    reloc_score_threshold_m: float = 0.12
    reloc_min_coarse_inlier_fraction: float = 0.35
    reloc_icp_gate_m: float = 0.45
    reloc_icp_max_step_m: float = 0.50
    reloc_icp_max_yaw_step_rad: float = 0.10
    reloc_verify_gate_m: float = 0.12
    reloc_min_inlier_fraction: float = 0.62
    reloc_max_median_residual_m: float = 0.035
    reloc_min_translation_m: float = 0.25
    reloc_min_improvement: float = 0.25
    reloc_max_translation_m: float = 4.5
    # Fallback when the local/wide search finds nothing (very large drift):
    # exhaustive absolute-pose search over the whole Echo map extent.
    reloc_global_fallback: bool = False
    reloc_global_step_m: float = 0.50
    reloc_global_yaw_step_rad: float = radians(10.0)
    reloc_global_refine_radius_m: float = 0.45
    reloc_global_refine_step_m: float = 0.10
    reloc_global_refine_yaw_rad: float = radians(10.0)
    reloc_global_refine_yaw_step_rad: float = radians(2.5)
    reloc_max_global_translation_m: float = 9.0
    reloc_max_rotation_rad: float = 0.40
    reloc_xy_sigma_m: float = 0.03
    reloc_yaw_sigma_rad: float = 0.02

    def __post_init__(self) -> None:
        if self.keyframe_stride < 1:
            raise ValueError("keyframe_stride must be positive")
        if not (0.0 < self.min_range_m < self.max_range_m):
            raise ValueError("range limits must satisfy 0 < min_range_m < max_range_m")
        if self.voxel_size_m <= 0.0:
            raise ValueError("voxel_size_m must be positive")
        if self.loop_radius_m <= 0.0:
            raise ValueError("loop_radius_m must be positive")
        if self.correction_max_translation_m <= 0.0 or self.correction_max_rotation_rad <= 0.0:
            raise ValueError("correction gate limits must be positive")
        if self.max_loop_candidates_per_keyframe < 0:
            raise ValueError("max_loop_candidates_per_keyframe cannot be negative")


@dataclass(frozen=True, slots=True)
class EchoScanSample:
    """One Echo scan expressed in the vehicle body frame plus its raw pose."""

    stamp_ns: int
    raw_pose: np.ndarray
    points_xy_m: np.ndarray


@dataclass(frozen=True, slots=True)
class EchoKeyframe:
    """Voxel-downsampled 2D Echo points in the first scan's body frame."""

    stamp_ns: int
    raw_pose: np.ndarray
    points_xy_m: np.ndarray


@dataclass(frozen=True, slots=True)
class IcpResult:
    """Point-to-line ICP result mapping source points into the target frame."""

    pose: np.ndarray
    inliers: int
    inlier_fraction: float
    median_residual_m: float
    translation_correction_m: float
    rotation_correction_rad: float


@dataclass(frozen=True, slots=True)
class LoopClosure:
    """Loop edge measurement mapping source keyframe into target keyframe."""

    target_index: int
    source_index: int
    measurement_pose: np.ndarray
    inliers: int
    inlier_fraction: float
    median_residual_m: float
    translation_correction_m: float
    rotation_correction_rad: float
    raw_distance_m: float
    relocalization: bool = False


@dataclass(frozen=True, slots=True)
class LoopClosureSearchResult:
    candidate_pairs: int
    accepted_pairs: int
    closures: tuple[LoopClosure, ...]


@dataclass(frozen=True, slots=True)
class EchoMapCorrection:
    """Current Echo pose-graph map->odom correction in FLU SE(2)."""

    stamp_ns: int
    keyframe_index: int
    pose: np.ndarray
    loop_count: int
    updated: bool


@dataclass(frozen=True, slots=True)
class EchoOnlineUpdate:
    """Result of one online scan update (normally a new keyframe)."""

    keyframe_index: int | None
    keyframe_count: int
    new_closure: LoopClosure | None
    optimized: bool
    correction: EchoMapCorrection | None


@dataclass(frozen=True, slots=True)
class _IcpTarget:
    tree: cKDTree
    normals: np.ndarray
    valid: np.ndarray


def wrap_angle(angle: float) -> float:
    return atan2(sin(angle), cos(angle))


def compose_pose(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """Return ``a * b`` for SE(2) poses ``(x_m, y_m, yaw_rad)``."""
    ax, ay, ayaw = float(a[0]), float(a[1]), float(a[2])
    bx, by, byaw = float(b[0]), float(b[1]), float(b[2])
    c, s = cos(ayaw), sin(ayaw)
    return np.array(
        [ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(ayaw + byaw)],
        dtype=float,
    )


def invert_pose(pose: Sequence[float]) -> np.ndarray:
    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    c, s = cos(yaw), sin(yaw)
    return np.array([-(c * x + s * y), s * x - c * y, -yaw], dtype=float)


def transform_points(pose: Sequence[float], points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return pts.copy()
    c, s = cos(float(pose[2])), sin(float(pose[2]))
    return np.column_stack((
        c * pts[:, 0] - s * pts[:, 1] + float(pose[0]),
        s * pts[:, 0] + c * pts[:, 1] + float(pose[1]),
    ))


def echo_scan_to_xy_points(
    scan: SonarScan,
    config: EchoPoseGraphConfig | None = None,
) -> np.ndarray:
    """Project gated Echo beams into body-frame horizontal ``(x_m, y_m)``."""
    cfg = EchoPoseGraphConfig() if config is None else config
    if scan.profile is None:
        raise ValueError("Echo pose graph requires a scan with a SensorProfile")
    ranges = scan.ranges_m
    valid = (
        scan.valid_mask
        & (ranges >= cfg.min_range_m)
        & (ranges <= cfg.max_range_m)
        & (scan.intensities >= cfg.min_intensity)
    )
    if not valid.any():
        return np.empty((0, 2), dtype=float)
    az = scan.azimuth_rad[valid]
    el = scan.elevation_rad[valid]
    r = ranges[valid]
    arm = np.asarray(scan.profile.mount_xyz_m, dtype=float)
    return np.column_stack((
        np.cos(el) * np.cos(az) * r + arm[0],
        np.cos(el) * np.sin(az) * r + arm[1],
    ))


def voxel_downsample(points: np.ndarray, voxel_size_m: float) -> np.ndarray:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return pts.copy()
    _, indices = np.unique(
        np.floor(pts / voxel_size_m).astype(np.int64), axis=0, return_index=True)
    return pts[np.sort(indices)]


def _build_keyframe_from_chunk(
    chunk: Sequence[EchoScanSample],
    config: EchoPoseGraphConfig,
) -> EchoKeyframe | None:
    if not chunk:
        return None
    first = chunk[0]
    raw0 = np.asarray(first.raw_pose, dtype=float)
    collected: list[np.ndarray] = []
    for sample in chunk:
        rawi = np.asarray(sample.raw_pose, dtype=float)
        rel = compose_pose(invert_pose(raw0), rawi)
        if (np.linalg.norm(rel[:2]) > config.max_keyframe_translation_m
                or abs(wrap_angle(float(rel[2]))) > config.max_keyframe_yaw_rad):
            continue
        body = np.asarray(sample.points_xy_m, dtype=float)
        if body.size == 0:
            continue
        collected.append(transform_points(rel, body))
    if not collected:
        return None
    points = voxel_downsample(np.vstack(collected), config.voxel_size_m)
    if len(points) < config.min_points_per_keyframe:
        return None
    return EchoKeyframe(
        stamp_ns=int(first.stamp_ns),
        raw_pose=raw0.copy(),
        points_xy_m=points.copy(),
    )


def build_keyframes(
    samples: Sequence[EchoScanSample],
    config: EchoPoseGraphConfig | None = None,
) -> list[EchoKeyframe]:
    """Accumulate consecutive scans into raw-pose-referenced keyframes."""
    cfg = EchoPoseGraphConfig() if config is None else config
    keyframes: list[EchoKeyframe] = []
    for start in range(0, len(samples), cfg.keyframe_stride):
        keyframe = _build_keyframe_from_chunk(
            samples[start:start + cfg.keyframe_stride], cfg)
        if keyframe is not None:
            keyframes.append(keyframe)
    return keyframes


def _prepare_target(points: np.ndarray, config: EchoPoseGraphConfig) -> _IcpTarget:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    tree = cKDTree(pts)
    n = len(pts)
    normals = np.zeros((n, 2), dtype=float)
    valid = np.zeros(n, dtype=bool)
    if n == 0:
        return _IcpTarget(tree=tree, normals=normals, valid=valid)
    k = min(config.normals_neighbors, n)
    if k < 3:
        return _IcpTarget(tree=tree, normals=normals, valid=valid)
    dist, ids = tree.query(pts, k=k, distance_upper_bound=config.normals_radius_m)
    dist = dist.reshape(n, k)
    ids = ids.reshape(n, k)
    for i in range(n):
        matched = np.isfinite(dist[i])
        if matched.sum() < 3:
            continue
        neighbors = pts[ids[i][matched]]
        cov = np.cov((neighbors - neighbors.mean(axis=0)).T)
        if cov.shape != (2, 2):
            continue
        eigenvalues, eigenvectors = np.linalg.eigh(cov)
        if (eigenvalues[1] > 1e-8
                and eigenvalues[0] <= config.normals_planarity_ratio * eigenvalues[1]):
            normals[i] = eigenvectors[:, 0]
            valid[i] = True
    return _IcpTarget(tree=tree, normals=normals, valid=valid)


def _match_prepared(
    source: np.ndarray,
    target: np.ndarray,
    target_data: _IcpTarget,
    init_pose: Sequence[float],
    config: EchoPoseGraphConfig,
) -> IcpResult | None:
    src = np.asarray(source, dtype=float).reshape(-1, 2)
    tgt = np.asarray(target, dtype=float).reshape(-1, 2)
    init = np.asarray(init_pose, dtype=float).reshape(3)
    if len(src) == 0 or len(tgt) < config.icp_min_inliers:
        return None
    tree, normals, valid = target_data.tree, target_data.normals, target_data.valid
    pose = init.copy()
    for _ in range(config.icp_iterations):
        moved = transform_points(pose, src)
        dist, ids = tree.query(moved, distance_upper_bound=config.icp_gate_m)
        matched = np.isfinite(dist)
        if matched.sum() < 12:
            return None
        source_indices = np.where(matched)[0]
        source_indices = source_indices[valid[ids[source_indices]]]
        if len(source_indices) < 10:
            return None
        points_world = moved[source_indices]
        nearest = tgt[ids[source_indices]]
        local_normals = normals[ids[source_indices]]
        residuals = np.sum(local_normals * (points_world - nearest), axis=1)
        weights = np.minimum(
            1.0, config.icp_huber_delta_m / np.maximum(np.abs(residuals), 1e-9))
        weighted_normals = local_normals * np.sqrt(weights)[:, None]
        jacobian = np.column_stack((
            weighted_normals[:, 0],
            weighted_normals[:, 1],
            weighted_normals[:, 0] * (-points_world[:, 1])
            + weighted_normals[:, 1] * points_world[:, 0],
        ))
        rhs = -residuals * np.sqrt(weights)
        hessian = jacobian.T @ jacobian
        gradient = jacobian.T @ rhs
        if np.linalg.cond(hessian) > 1e10:
            return None
        step = np.linalg.solve(hessian + 1e-7 * np.eye(3), gradient)
        if (np.linalg.norm(step[:2]) > config.icp_max_step_m
                or abs(step[2]) > config.icp_max_yaw_step_rad):
            return None
        step[2] = np.clip(step[2], -config.icp_max_yaw_step_rad, config.icp_max_yaw_step_rad)
        pose = compose_pose(step, pose)
        if np.linalg.norm(step[:2]) < 2e-4 and abs(step[2]) < 2e-4:
            break
    moved = transform_points(pose, src)
    dist, _ = tree.query(moved, distance_upper_bound=config.icp_verify_gate_m)
    matched = np.isfinite(dist)
    inlier_fraction = float(matched.mean())
    median_residual = float(np.median(dist[matched])) if matched.any() else 9.0
    if (int(matched.sum()) < config.icp_min_inliers
            or inlier_fraction < config.icp_min_inlier_fraction
            or median_residual > config.icp_max_median_residual_m):
        return None
    correction = compose_pose(invert_pose(init), pose)
    return IcpResult(
        pose=pose,
        inliers=int(matched.sum()),
        inlier_fraction=inlier_fraction,
        median_residual_m=median_residual,
        translation_correction_m=float(np.linalg.norm(correction[:2])),
        rotation_correction_rad=float(abs(wrap_angle(correction[2]))),
    )


def match_scan_points(
    source_xy_m: np.ndarray,
    target_xy_m: np.ndarray,
    init_pose: Sequence[float],
    config: EchoPoseGraphConfig | None = None,
) -> IcpResult | None:
    """Align source points into the target frame with point-to-line ICP."""
    cfg = EchoPoseGraphConfig() if config is None else config
    target = np.asarray(target_xy_m, dtype=float)
    return _match_prepared(
        source_xy_m, target, _prepare_target(target, cfg), init_pose, cfg)


def _loop_closure_for_pair(
    target_index: int,
    source_index: int,
    keyframes: Sequence[EchoKeyframe],
    raw_poses: np.ndarray,
    targets: Sequence[_IcpTarget],
    config: EchoPoseGraphConfig,
) -> LoopClosure | None:
    init = compose_pose(
        invert_pose(raw_poses[target_index]), raw_poses[source_index])
    result = _match_prepared(
        keyframes[source_index].points_xy_m,
        keyframes[target_index].points_xy_m,
        targets[target_index],
        init,
        config,
    )
    if result is None:
        return None
    if (result.translation_correction_m > config.loop_max_translation_correction_m
            or result.rotation_correction_rad > config.loop_max_rotation_correction_rad
            or result.inlier_fraction < config.loop_min_inlier_fraction
            or result.median_residual_m > config.loop_max_median_residual_m):
        return None
    raw_distance = float(np.linalg.norm(
        raw_poses[source_index, :2] - raw_poses[target_index, :2]))
    return LoopClosure(
        target_index=target_index,
        source_index=source_index,
        measurement_pose=result.pose,
        inliers=result.inliers,
        inlier_fraction=result.inlier_fraction,
        median_residual_m=result.median_residual_m,
        translation_correction_m=result.translation_correction_m,
        rotation_correction_rad=result.rotation_correction_rad,
        raw_distance_m=raw_distance,
    )


def find_loop_closures(
    keyframes: Sequence[EchoKeyframe],
    raw_poses: np.ndarray,
    config: EchoPoseGraphConfig | None = None,
) -> LoopClosureSearchResult:
    """Find and verify candidate loop closures among raw-pose keyframes.

    The measurement on each returned edge maps the source keyframe into the
    target keyframe frame.  At most the best closure per source keyframe is
    kept so one revisit segment does not swamp the pose graph with correlated
    edges.
    """
    cfg = EchoPoseGraphConfig() if config is None else config
    poses = np.asarray(raw_poses, dtype=float)
    count = len(keyframes)
    if count != poses.shape[0]:
        raise ValueError("keyframes and raw_poses length mismatch")
    if count < 2:
        return LoopClosureSearchResult(candidate_pairs=0, accepted_pairs=0, closures=())
    raw_xy = poses[:, :2]
    stamps_s = np.array([kf.stamp_ns for kf in keyframes], dtype=float) * 1e-9
    tree = cKDTree(raw_xy)
    candidates: list[tuple[int, int]] = []
    for k in range(count):
        for j in tree.query_ball_point(raw_xy[k], cfg.loop_radius_m):
            j = int(j)
            if j >= k:
                continue
            if stamps_s[k] - stamps_s[j] < cfg.loop_min_time_gap_s:
                continue
            if abs(wrap_angle(float(poses[k, 2] - poses[j, 2]))) > cfg.loop_max_yaw_diff_rad:
                continue
            candidates.append((j, k))

    targets = [_prepare_target(kf.points_xy_m, cfg) for kf in keyframes]
    accepted: list[tuple[LoopClosure, float]] = []
    for j, k in candidates:
        closure = _loop_closure_for_pair(j, k, keyframes, poses, targets, cfg)
        if closure is None:
            continue
        score = (closure.median_residual_m + 0.10 * closure.raw_distance_m
                 + 0.20 * closure.translation_correction_m)
        accepted.append((closure, score))

    best_by_source: dict[int, tuple[float, LoopClosure]] = {}
    for closure, score in accepted:
        previous = best_by_source.get(closure.source_index)
        if previous is None or score < previous[0]:
            best_by_source[closure.source_index] = (score, closure)
    selected = tuple(
        closure for _, closure in sorted(
            best_by_source.values(), key=lambda item: item[1].source_index))
    return LoopClosureSearchResult(
        candidate_pairs=len(candidates),
        accepted_pairs=len(accepted),
        closures=selected,
    )


def optimize_pose_graph(
    raw_poses: np.ndarray,
    loop_closures: Sequence[LoopClosure],
    config: EchoPoseGraphConfig | None = None,
) -> np.ndarray:
    """Optimize an SE(2) pose graph initialized from raw odometry poses."""
    cfg = EchoPoseGraphConfig() if config is None else config
    poses = np.asarray(raw_poses, dtype=float)
    if poses.ndim != 2 or poses.shape[1] != 3:
        raise ValueError("raw_poses must have shape (K, 3)")
    count = poses.shape[0]
    if count == 0:
        return poses.copy()
    if count == 1:
        return poses.copy()

    # edge mode: 'odom' (tight, yaw used), 'loop' (robust Huber) and
    # 'reloc' (verified global relocalization, strong, no Huber rejection).
    edges: list[tuple[int, int, np.ndarray, float, float, str]] = []
    for i in range(count - 1):
        measurement = compose_pose(invert_pose(poses[i]), poses[i + 1])
        edges.append((i, i + 1, measurement, cfg.odom_xy_sigma_m, cfg.odom_yaw_sigma_rad, 'odom'))
    for closure in loop_closures:
        if not (0 <= closure.target_index < count and 0 <= closure.source_index < count):
            raise ValueError("loop closure index out of range")
        reloc = bool(getattr(closure, 'relocalization', False))
        edges.append((
            closure.target_index,
            closure.source_index,
            np.asarray(closure.measurement_pose, dtype=float),
            cfg.reloc_xy_sigma_m if reloc else cfg.loop_xy_sigma_m,
            cfg.reloc_yaw_sigma_rad if reloc else cfg.loop_yaw_sigma_rad,
            'reloc' if reloc else 'loop',
        ))

    estimate = poses.copy()
    for _ in range(cfg.graph_iterations):
        rr: list[int] = []
        cc: list[int] = []
        vv: list[float] = []
        gradient = np.zeros(3 * count, dtype=float)
        for i, j, measurement, sigma_xy, sigma_yaw, mode in edges:
            is_loop = mode == 'loop'
            is_reloc = mode == 'reloc'
            xi, yi, ti = estimate[i]
            xj, yj, tj = estimate[j]
            c, s = cos(float(ti)), sin(float(ti))
            dx, dy = float(xj - xi), float(yj - yi)
            px, py = c * dx + s * dy, -s * dx + c * dy
            pth = wrap_angle(float(tj - ti))
            use_yaw = is_reloc or (not is_loop) or cfg.use_loop_yaw
            yaw_residual = wrap_angle(pth - float(measurement[2])) if use_yaw else 0.0
            residual = np.array([
                px - measurement[0],
                py - measurement[1],
                yaw_residual,
            ])
            whitened_sq = ((residual[0] / sigma_xy) ** 2
                           + (residual[1] / sigma_xy) ** 2)
            if use_yaw:
                whitened_sq += (residual[2] / sigma_yaw) ** 2
            whitened_norm = float(np.sqrt(whitened_sq))
            weight_scale = 1.0
            if is_loop and whitened_norm > cfg.huber_soft_threshold:
                weight_scale = float(np.sqrt(
                    cfg.huber_soft_threshold / whitened_norm))
            if is_loop and whitened_norm > cfg.huber_reject_threshold:
                continue
            yaw_information = 1.0 / (sigma_yaw ** 2) if use_yaw else 0.0
            weight = (weight_scale ** 2) * np.diag([
                1.0 / (sigma_xy ** 2), 1.0 / (sigma_xy ** 2), yaw_information])
            jacobian = np.zeros((3, 6), dtype=float)
            jacobian[0, 0], jacobian[0, 1], jacobian[0, 2] = -c, -s, py
            jacobian[1, 0], jacobian[1, 1], jacobian[1, 2] = s, -c, -px
            jacobian[2, 2] = -1.0
            jacobian[0, 3], jacobian[0, 4] = c, s
            jacobian[1, 3], jacobian[1, 4] = -s, c
            jacobian[2, 5] = 1.0
            jacobian_weighted = jacobian.T @ weight
            hessian_block = jacobian_weighted @ jacobian
            gradient_block = jacobian_weighted @ residual
            indices = [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2]
            for a in range(6):
                gradient[indices[a]] += gradient_block[a]
                for b in range(6):
                    rr.append(indices[a])
                    cc.append(indices[b])
                    vv.append(float(hessian_block[a, b]))

        prior_weight = 1e8
        for a in range(3):
            rr.append(a)
            cc.append(a)
            vv.append(prior_weight)
            gradient[a] += prior_weight * (estimate[0, a] - poses[0, a])
        hessian = coo_matrix(
            (vv, (rr, cc)), shape=(3 * count, 3 * count)).tocsr()
        try:
            delta = spsolve(
                hessian + 1e-6 * eye(3 * count, format="csr"), -gradient)
        except Exception:
            break
        if not np.isfinite(delta).all():
            break
        estimate += delta.reshape(count, 3)
        estimate[:, 2] = np.array([wrap_angle(float(v)) for v in estimate[:, 2]])
        if np.linalg.norm(delta) < 1e-5:
            break
    return estimate



def _grid_distance_field(points: np.ndarray, cell_m: float):
    """2D Euclidean distance field (metres) of ``points`` on a regular grid."""
    from scipy.ndimage import distance_transform_edt

    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    lo = pts.min(0) - 3.0 * cell_m
    hi = pts.max(0) + 3.0 * cell_m
    shape = np.maximum(np.ceil((hi - lo) / cell_m).astype(int) + 1, 2)
    free = np.ones((int(shape[0]), int(shape[1])), dtype=bool)
    idx = np.floor((pts - lo) / cell_m).astype(int)
    idx[:, 0] = np.clip(idx[:, 0], 0, shape[0] - 1)
    idx[:, 1] = np.clip(idx[:, 1], 0, shape[1] - 1)
    free[idx[:, 0], idx[:, 1]] = False
    dist = distance_transform_edt(free) * cell_m
    return lo, dist


def _best_reloc_grid(base, center, lo, dist, config, xs, ys, yaws):
    """Best coarse (score, dx, dy, dyaw) of a shift/yaw grid around the map."""
    cell = config.reloc_grid_cell_m
    rel = np.asarray(base, dtype=float) - np.asarray(center, dtype=float)
    dxs, dys = np.meshgrid(xs, ys, indexing='ij')
    shifts = np.column_stack((dxs.ravel(), dys.ravel()))
    shape = dist.shape
    best = (-1.0, 0.0, 0.0, 0.0)
    for dyaw in yaws:
        c, s = cos(float(dyaw)), sin(float(dyaw))
        rot = np.column_stack((c * rel[:, 0] - s * rel[:, 1],
                               s * rel[:, 0] + c * rel[:, 1]))
        pts = rot[None, :, :] + np.asarray(center)[None, None, :] + shifts[:, None, :]
        idx = np.floor((pts - lo) / cell).astype(int)
        inside = ((idx[..., 0] >= 0) & (idx[..., 0] < shape[0])
                  & (idx[..., 1] >= 0) & (idx[..., 1] < shape[1]))
        ii = np.clip(idx[..., 0], 0, shape[0] - 1)
        jj = np.clip(idx[..., 1], 0, shape[1] - 1)
        d = np.where(inside, dist[ii, jj], 99.0)
        score = (d <= config.reloc_score_threshold_m).mean(axis=1)
        k = int(np.argmax(score))
        if float(score[k]) > best[0]:
            best = (float(score[k]), float(shifts[k, 0]), float(shifts[k, 1]), float(dyaw))
    return best


def _refine_reloc(base, center, lo, dist, config, coarse):
    rr = config.reloc_refine_radius_m
    rx = np.arange(coarse[1] - rr, coarse[1] + rr + 1e-9, config.reloc_refine_step_m)
    ry = np.arange(coarse[2] - rr, coarse[2] + rr + 1e-9, config.reloc_refine_step_m)
    ryaw = config.reloc_refine_yaw_rad
    yaws = np.arange(coarse[3] - ryaw, coarse[3] + ryaw + 1e-9,
                     config.reloc_refine_yaw_step_rad)
    refined = _best_reloc_grid(base, center, lo, dist, config, rx, ry, yaws)
    return refined if refined[0] >= coarse[0] else coarse


def _coarse_relocalization(scan_body, raw_pose, lo, dist, config):
    """Fine + wide exhaustive SE(2) search of the raw pose around the Echo map."""
    base = transform_points(raw_pose, scan_body)
    center = np.array([float(raw_pose[0]), float(raw_pose[1])])
    r = config.reloc_search_radius_m
    xs = np.arange(-r, r + 1e-9, config.reloc_search_step_m)
    yaws = np.arange(-config.reloc_search_yaw_rad,
                     config.reloc_search_yaw_rad + 1e-9,
                     config.reloc_search_yaw_step_rad)
    fine = _refine_reloc(base, center, lo, dist, config,
                         _best_reloc_grid(base, center, lo, dist, config, xs, xs, yaws))
    if config.reloc_wide_radius_m <= r:
        return fine
    rw = config.reloc_wide_radius_m
    xw = np.arange(-rw, rw + 1e-9, config.reloc_wide_step_m)
    yw = np.arange(-config.reloc_search_yaw_rad,
                   config.reloc_search_yaw_rad + 1e-9,
                   config.reloc_wide_yaw_step_rad)
    wide = _refine_reloc(base, center, lo, dist, config,
                         _best_reloc_grid(base, center, lo, dist, config, xw, xw, yw))
    return wide if wide[0] > fine[0] else fine


def _best_abs_reloc_grid(scan, lo, dist, config, xs, ys, yaws):
    """Score absolute map-frame poses (x, y, yaw) of ``scan`` against the map."""
    cell = config.reloc_grid_cell_m
    shape = dist.shape
    dxs, dys = np.meshgrid(xs, ys, indexing='ij')
    shifts = np.column_stack((dxs.ravel(), dys.ravel()))
    best = (-1.0, 0.0, 0.0, 0.0)
    pts0 = np.asarray(scan, dtype=float)
    for yaw in yaws:
        c, s = cos(float(yaw)), sin(float(yaw))
        rot = np.column_stack((c * pts0[:, 0] - s * pts0[:, 1],
                               s * pts0[:, 0] + c * pts0[:, 1]))
        pts = rot[None, :, :] + shifts[:, None, :]
        idx = np.floor((pts - lo) / cell).astype(int)
        inside = ((idx[..., 0] >= 0) & (idx[..., 0] < shape[0])
                  & (idx[..., 1] >= 0) & (idx[..., 1] < shape[1]))
        ii = np.clip(idx[..., 0], 0, shape[0] - 1)
        jj = np.clip(idx[..., 1], 0, shape[1] - 1)
        d = np.where(inside, dist[ii, jj], 99.0)
        score = (d <= config.reloc_score_threshold_m).mean(axis=1)
        k = int(np.argmax(score))
        if float(score[k]) > best[0]:
            best = (float(score[k]), float(shifts[k, 0]), float(shifts[k, 1]), float(yaw))
    return best


def _global_relocalization(scan, map_pts, lo, dist, config):
    """Exhaustive absolute-pose search over the whole Echo map extent."""
    xy = np.asarray(map_pts, dtype=float)
    x0, y0 = xy.min(0)
    x1, y1 = xy.max(0)
    xs = np.arange(x0, x1 + 1e-9, config.reloc_global_step_m)
    ys = np.arange(y0, y1 + 1e-9, config.reloc_global_step_m)
    yaws = np.arange(0.0, 2.0 * np.pi, config.reloc_global_yaw_step_rad)
    coarse = _best_abs_reloc_grid(scan, lo, dist, config, xs, ys, yaws)
    if coarse[0] < 0.0:
        return None
    rr = config.reloc_global_refine_radius_m
    rx = np.arange(coarse[1] - rr, coarse[1] + rr + 1e-9, config.reloc_global_refine_step_m)
    ry = np.arange(coarse[2] - rr, coarse[2] + rr + 1e-9, config.reloc_global_refine_step_m)
    ryaw = config.reloc_global_refine_yaw_rad
    yaws2 = np.arange(coarse[3] - ryaw, coarse[3] + ryaw + 1e-9,
                      config.reloc_global_refine_yaw_step_rad)
    refined = _best_abs_reloc_grid(scan, lo, dist, config, rx, ry, yaws2)
    return refined if refined[0] >= coarse[0] else coarse


def correction_within_gate(
    correction_pose: Sequence[float],
    config: EchoPoseGraphConfig | None = None,
) -> bool:
    """Check a map->odom correction against the configured plausibility gate."""
    cfg = EchoPoseGraphConfig() if config is None else config
    pose = np.asarray(correction_pose, dtype=float).reshape(3)
    return bool(
        np.linalg.norm(pose[:2]) <= cfg.correction_max_translation_m
        and abs(wrap_angle(float(pose[2]))) <= cfg.correction_max_rotation_rad
    )


class EchoPoseGraphOnline:
    """Causal online keyframe Echo tracker exposing map->odom corrections.

    Scans are accumulated with the configured keyframe stride.  Each new
    keyframe is matched only against older keyframes, and the whole pose graph
    is re-optimized only when a new verified loop closure is accepted.  The
    latest map->odom SE(2) correction is held between optimizations, like a
    normal pose-graph map->odom transform.
    """

    def __init__(self, config: EchoPoseGraphConfig | None = None) -> None:
        self.config = EchoPoseGraphConfig() if config is None else config
        self._pending: list[EchoScanSample] = []
        self._keyframes: list[EchoKeyframe] = []
        self._targets: list[_IcpTarget] = []
        self._raw_poses: list[np.ndarray] = []
        self._stamps_s: list[float] = []
        self._closures: list[LoopClosure] = []
        self._latest_correction = np.zeros(3, dtype=float)
        self._map_poses = np.empty((0, 3), dtype=float)
        self.candidate_pairs = 0
        self.accepted_pairs = 0
        self.optimizations = 0
        self.relocalizations = 0

    @property
    def keyframes(self) -> tuple[EchoKeyframe, ...]:
        return tuple(self._keyframes)

    @property
    def closures(self) -> tuple[LoopClosure, ...]:
        return tuple(self._closures)

    @property
    def raw_poses(self) -> np.ndarray:
        if not self._raw_poses:
            return np.empty((0, 3), dtype=float)
        return np.asarray(self._raw_poses, dtype=float)

    @property
    def latest_correction(self) -> np.ndarray:
        return self._latest_correction.copy()

    @property
    def map_poses(self) -> np.ndarray:
        return self._map_poses.copy()

    def add_scan(
        self,
        stamp_ns: int,
        raw_pose: Sequence[float],
        points_xy_m: np.ndarray,
    ) -> EchoOnlineUpdate:
        cfg = self.config
        pose = np.asarray(raw_pose, dtype=float).reshape(3)
        points = np.asarray(points_xy_m, dtype=float).reshape(-1, 2)
        if len(points) < cfg.min_sample_points:
            return EchoOnlineUpdate(None, len(self._keyframes), None, False, None)
        self._pending.append(EchoScanSample(int(stamp_ns), pose.copy(), points.copy()))
        if len(self._pending) < cfg.keyframe_stride:
            return EchoOnlineUpdate(None, len(self._keyframes), None, False, None)

        chunk = self._pending[:cfg.keyframe_stride]
        del self._pending[:cfg.keyframe_stride]
        keyframe = _build_keyframe_from_chunk(chunk, cfg)
        if keyframe is None:
            return EchoOnlineUpdate(None, len(self._keyframes), None, False, None)
        return self._process_keyframe(keyframe)

    def flush(self) -> EchoOnlineUpdate | None:
        """Finalize any partial keyframe at shutdown/replay end."""
        if not self._pending:
            return None
        chunk = self._pending
        self._pending = []
        keyframe = _build_keyframe_from_chunk(chunk, self.config)
        if keyframe is None:
            return EchoOnlineUpdate(None, len(self._keyframes), None, False, None)
        return self._process_keyframe(keyframe)

    def _process_keyframe(self, keyframe: EchoKeyframe) -> EchoOnlineUpdate:
        cfg = self.config
        self._keyframes.append(keyframe)
        self._raw_poses.append(keyframe.raw_pose.copy())
        self._map_poses = np.vstack([self._map_poses, keyframe.raw_pose.reshape(1, 3)])
        self._targets.append(_prepare_target(keyframe.points_xy_m, cfg))
        self._stamps_s.append(keyframe.stamp_ns * 1e-9)
        k = len(self._keyframes) - 1
        poses = self.raw_poses

        candidate_js: list[int] = []
        for j in range(k):
            if np.linalg.norm(poses[j, :2] - poses[k, :2]) > cfg.loop_radius_m:
                continue
            if self._stamps_s[k] - self._stamps_s[j] < cfg.loop_min_time_gap_s:
                continue
            if abs(wrap_angle(float(poses[k, 2] - poses[j, 2]))) > cfg.loop_max_yaw_diff_rad:
                continue
            candidate_js.append(j)
        self.candidate_pairs += len(candidate_js)
        limit = int(cfg.max_loop_candidates_per_keyframe)
        if limit > 0 and len(candidate_js) > limit:
            # A stationary revisit can put hundreds of old keyframes inside the
            # loop radius; cap ICP work per keyframe while keeping spatial and
            # temporal spread (nearest candidates, evenly sampled along time).
            candidate_js.sort(
                key=lambda j: float(np.linalg.norm(poses[j, :2] - poses[k, :2])))
            stride = len(candidate_js) / float(limit)
            candidate_js = [candidate_js[int(i * stride)] for i in range(limit)]

        new_closure: LoopClosure | None = None
        best_score = float("inf")
        for j in candidate_js:
            closure = _loop_closure_for_pair(
                j, k, self._keyframes, poses, self._targets, cfg)
            if closure is None:
                continue
            self.accepted_pairs += 1
            score = (closure.median_residual_m + 0.10 * closure.raw_distance_m
                     + 0.20 * closure.translation_correction_m)
            if score < best_score:
                best_score = score
                new_closure = closure

        optimized = False
        if new_closure is not None:
            self._closures.append(new_closure)
            optimized_poses = optimize_pose_graph(poses, self._closures, cfg)
            self.optimizations += 1
            self._map_poses = optimized_poses
            self._latest_correction = compose_pose(
                optimized_poses[k], invert_pose(poses[k]))
            optimized = True
        if cfg.relocalization_enabled:
            reloc = self._relocalize(k)
            if reloc is not None:
                # Trial optimization must not move the history used to validate it.
                trial = optimize_pose_graph(poses, [*self._closures, reloc], cfg)
                if np.isfinite(trial).all():
                    j = reloc.target_index
                    relative = compose_pose(invert_pose(self._map_poses[j]), trial[k])
                    # The graph also fits odometry. Check its compromise at
                    # the ordinary ICP radius, retaining reciprocal geometry.
                    support = self._reloc_support(k, j, relative, cfg.icp_verify_gate_m)
                    if support is not None and support[1] >= cfg.loop_min_inlier_fraction:
                        self._closures.append(reloc)
                        self.relocalizations += 1
                        self.optimizations += 1
                        self._map_poses = trial
                        self._latest_correction = compose_pose(trial[k], invert_pose(poses[k]))
                        optimized = True

        correction = EchoMapCorrection(
            stamp_ns=int(keyframe.stamp_ns),
            keyframe_index=k,
            pose=self._latest_correction.copy(),
            loop_count=len(self._closures),
            updated=new_closure is not None,
        )
        return EchoOnlineUpdate(
            keyframe_index=k,
            keyframe_count=len(self._keyframes),
            new_closure=new_closure,
            optimized=optimized,
            correction=correction,
        )

    def _reloc_support(
        self, k: int, j: int, relative: np.ndarray, gate_m: float,
    ) -> tuple[int, float, float] | None:
        """Keep the original overlap score, but require independent SE(2) support."""
        cfg = self.config
        target = self._targets[j]
        moved = transform_points(relative, self._keyframes[k].points_xy_m)
        distances, ids = target.tree.query(moved, distance_upper_bound=gate_m)
        hits = np.flatnonzero(np.isfinite(distances))
        if len(hits) < cfg.icp_min_inliers:
            return None

        # A target can support at most one source. Reuse the source's body-frame tree.
        indices = ids[hits]
        points = self._keyframes[j].points_xy_m[indices]
        _, reverse = self._targets[k].tree.query(transform_points(invert_pose(relative), points))
        mutual = (reverse == hits) & target.valid[indices]
        if np.count_nonzero(mutual) < cfg.icp_min_inliers:
            return None

        # Normalize yaw by the footprint radius. A relocation-gate motion in the
        # weakest direction must move the point-to-line residuals by a voxel RMS.
        centered = points[mutual]
        centered -= centered.mean(axis=0)
        radius = np.sqrt(np.mean(np.sum(centered ** 2, axis=1)))
        normals = target.normals[indices[mutual]]
        yaw = (centered[:, 0] * normals[:, 1] - centered[:, 1] * normals[:, 0])
        jacobian = np.column_stack((normals, yaw / max(radius, cfg.reloc_verify_gate_m)))
        weakest = np.linalg.eigvalsh(jacobian.T @ jacobian / len(jacobian))[0]
        if weakest * cfg.reloc_verify_gate_m ** 2 < cfg.voxel_size_m ** 2:
            return None
        return len(hits), len(hits) / len(moved), float(np.median(distances[hits]))

    def _verify_reloc_candidate(self, k: int, candidate: np.ndarray,
                                old: list[int], max_translation: float) -> LoopClosure | None:
        """Wide-gate ICP verification of a map-frame pose candidate for kf k."""
        cfg = self.config
        poses = self.raw_poses
        d_old = np.linalg.norm(self._map_poses[old, :2] - candidate[:2], axis=1)
        order = np.argsort(d_old)[:3]
        reloc_cfg = replace(
            cfg,
            icp_gate_m=cfg.reloc_icp_gate_m,
            icp_max_step_m=cfg.reloc_icp_max_step_m,
            icp_max_yaw_step_rad=cfg.reloc_icp_max_yaw_step_rad,
            icp_verify_gate_m=cfg.reloc_verify_gate_m,
            icp_min_inlier_fraction=0.0,
            icp_max_median_residual_m=9.0,
        )
        best_closure: LoopClosure | None = None
        for oi in order:
            j = old[int(oi)]
            target = self._targets[j]
            init = compose_pose(invert_pose(self._map_poses[j]), candidate)
            result = _match_prepared(
                self._keyframes[k].points_xy_m,
                self._keyframes[j].points_xy_m,
                target, init, reloc_cfg)
            if result is None:
                continue
            support = self._reloc_support(k, j, result.pose, cfg.reloc_verify_gate_m)
            if support is None:
                continue
            inliers, inlier_fraction, median_residual = support
            init0 = compose_pose(invert_pose(self._map_poses[j]), poses[k])
            d0, _ = target.tree.query(
                transform_points(init0, self._keyframes[k].points_xy_m),
                distance_upper_bound=cfg.reloc_verify_gate_m)
            baseline_fraction = float(np.isfinite(d0).mean())
            if (inlier_fraction < cfg.reloc_min_inlier_fraction
                    or median_residual > cfg.reloc_max_median_residual_m
                    or inlier_fraction - baseline_fraction < cfg.reloc_min_improvement):
                continue
            total = compose_pose(compose_pose(self._map_poses[j], result.pose),
                                 invert_pose(poses[k]))
            translation = float(np.linalg.norm(total[:2]))
            rotation = float(abs(wrap_angle(float(total[2]))))
            if (translation < cfg.reloc_min_translation_m
                    or translation > max_translation
                    or rotation > cfg.reloc_max_rotation_rad):
                continue
            raw_distance = float(np.linalg.norm(poses[k, :2] - poses[j, :2]))
            closure = LoopClosure(
                target_index=j,
                source_index=k,
                measurement_pose=result.pose,
                inliers=inliers,
                inlier_fraction=inlier_fraction,
                median_residual_m=median_residual,
                translation_correction_m=translation,
                rotation_correction_rad=rotation,
                raw_distance_m=raw_distance,
                relocalization=True,
            )
            if best_closure is None or inlier_fraction > best_closure.inlier_fraction:
                best_closure = closure
        return best_closure

    def _relocalize(self, k: int) -> LoopClosure | None:
        """Global scan-to-map relocalization of keyframe ``k``.

        The persistent Echo map is rebuilt from older keyframes at their
        current optimized poses; the new keyframe is coarsely searched around
        its raw-odometry pose (fine + wide) and verified with wide-gate ICP.
        When that fails (very large drift), an exhaustive absolute-pose search
        over the whole map extent is tried as a fallback.
        """
        cfg = self.config
        poses = self.raw_poses
        stamps = self._stamps_s
        old = [j for j in range(k)
               if stamps[k] - stamps[j] >= cfg.reloc_min_time_gap_s]
        if len(old) < cfg.reloc_min_old_keyframes:
            return None
        map_pts = np.vstack([
            transform_points(self._map_poses[j], self._keyframes[j].points_xy_m)
            for j in old])
        map_pts = voxel_downsample(map_pts, cfg.reloc_map_voxel_m)
        if len(map_pts) < 30:
            return None
        lo, dist = _grid_distance_field(map_pts, cfg.reloc_grid_cell_m)
        scan = self._keyframes[k].points_xy_m
        if len(scan) > 250:
            scan = scan[:: int(np.ceil(len(scan) / 250.0))]
        best = _coarse_relocalization(scan, poses[k], lo, dist, cfg)
        if best is not None and best[0] >= cfg.reloc_min_coarse_inlier_fraction:
            _, dx, dy, dyaw = best
            closure = self._verify_reloc_candidate(
                k, compose_pose((dx, dy, dyaw), poses[k]), old,
                cfg.reloc_max_translation_m)
            if closure is not None:
                return closure
        if not cfg.reloc_global_fallback:
            return None
        best_abs = _global_relocalization(scan, map_pts, lo, dist, cfg)
        if best_abs is None or best_abs[0] < cfg.reloc_min_coarse_inlier_fraction:
            return None
        _, gx, gy, gyaw = best_abs
        return self._verify_reloc_candidate(
            k, np.array([gx, gy, gyaw], dtype=float), old,
            cfg.reloc_max_global_translation_m)


__all__ = [
    "EchoKeyframe",
    "EchoMapCorrection",
    "EchoOnlineUpdate",
    "EchoPoseGraphConfig",
    "EchoPoseGraphOnline",
    "_coarse_relocalization",
    "_global_relocalization",
    "_grid_distance_field",
    "EchoScanSample",
    "IcpResult",
    "LoopClosure",
    "LoopClosureSearchResult",
    "build_keyframes",
    "compose_pose",
    "correction_within_gate",
    "echo_scan_to_xy_points",
    "find_loop_closures",
    "invert_pose",
    "match_scan_points",
    "optimize_pose_graph",
    "transform_points",
    "voxel_downsample",
    "wrap_angle",
]
