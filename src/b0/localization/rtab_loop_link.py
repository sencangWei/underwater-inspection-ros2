"""Convert verified Echo/Omni loop closures into RTAB-Map user-closure links.

The acoustic pose graph works in the 2-D ``stage3_odom`` FLU plane, while
RTAB-Map stores 6-DoF relative links between its keyframe/base_link nodes.
This module keeps the timestamp-to-node matching, odometry stamp-offset
compensation and information-matrix construction pure and testable; the ROS
adapter only calls the RTAB-Map ``add_link`` service.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Sequence

import numpy as np

from .echo_pose_graph import (
    EchoKeyframe,
    EchoPoseGraphConfig,
    LoopClosure,
    compose_pose,
    invert_pose,
    wrap_angle,
)

RTAB_USER_CLOSURE_TYPE = 4  # rtabmap::Link::kUserClosure


@dataclass(frozen=True, slots=True)
class RtabLoopLink:
    """One 6-DoF RTAB-Map user-closure link built from a 2-D acoustic loop."""

    from_id: int
    to_id: int
    type: int
    pose: np.ndarray
    information: np.ndarray


def nearest_node(
    stamps_ns: Sequence[int],
    ids: Sequence[int],
    stamp_ns: int,
    tolerance_ns: int,
    allowed_ids: Sequence[int] | set[int] | None = None,
) -> tuple[int, int] | None:
    """Return ``(node_id, node_stamp_ns)`` nearest to ``stamp_ns`` in tolerance.

    ``allowed_ids`` optionally restricts matching to nodes currently present
    in RTAB-Map's working memory; a missing nearest node then falls back to the
    nearest allowed node still inside the tolerance.
    """
    if len(stamps_ns) != len(ids):
        raise ValueError("stamps_ns and ids length mismatch")
    if not stamps_ns or tolerance_ns < 0:
        return None
    target = int(stamp_ns)
    limit = int(tolerance_ns)
    allowed = None if allowed_ids is None else {int(value) for value in allowed_ids}
    best_index = None
    best_key = None
    for index, (stamp, node_id) in enumerate(zip(stamps_ns, ids)):
        node_id = int(node_id)
        if node_id <= 0 or (allowed is not None and node_id not in allowed):
            continue
        distance = abs(int(stamp) - target)
        if distance > limit:
            continue
        key = (distance, node_id)
        if best_key is None or key < best_key:
            best_key = key
            best_index = index
    if best_index is None:
        return None
    return int(ids[best_index]), int(stamps_ns[best_index])


def rtab_link_z(
    xy: Sequence[float], source_z: float, target_z: float, source_up: Sequence[float],
) -> float:
    """Complete a planar source->target link using pressure-backed odometry.

    The two node heights are in odom. The translation is in the source
    body frame, so its projection onto world up must equal target_z-source_z.
    """
    ux, uy, uz = source_up
    if not isfinite(uz) or abs(uz) < 1e-6:
        raise ValueError("cannot resolve link z when body z is horizontal")
    z = (target_z - source_z - ux * xy[0] - uy * xy[1]) / uz
    if not isfinite(z):
        raise ValueError("invalid vertical displacement for RTAB link")
    return float(z)


def rtab_link_information(config: EchoPoseGraphConfig | None = None) -> np.ndarray:
    """Return a positive-definite 6x6 information matrix for a 2-D closure link.

    RTAB-Map expects inverse covariance in ``[x, y, z, roll, pitch, yaw]``
    order. The acoustic closure is trusted mainly in horizontal translation;
    out-of-plane axes stay weakly constrained so the existing visual/odometry
    graph keeps authority for z, roll and pitch.
    """
    cfg = EchoPoseGraphConfig() if config is None else config
    xy = 1.0 / (cfg.loop_xy_sigma_m ** 2)
    yaw_sigma = cfg.loop_yaw_sigma_rad if cfg.use_loop_yaw else 1.0
    diag = (xy, xy, 1.0, 1.0, 1.0, 1.0 / (yaw_sigma ** 2))
    info = np.zeros((6, 6), dtype=float)
    np.fill_diagonal(info, diag)
    return info


def build_rtab_loop_link(
    *,
    target_node_id: int,
    source_node_id: int,
    target_node_raw_pose: Sequence[float],
    source_node_raw_pose: Sequence[float],
    closure: LoopClosure,
    keyframes: Sequence[EchoKeyframe],
    raw_poses: np.ndarray,
    config: EchoPoseGraphConfig | None = None,
) -> RtabLoopLink:
    """Build a 6-DoF RTAB link from a verified 2-D acoustic loop closure.

    ``closure.measurement_pose`` maps source-keyframe body coordinates into
    target-keyframe body coordinates (``T_target^-1 T_source``). RTAB-Map link
    transforms map the ``to`` frame into the ``from`` frame (``T_from^-1
    T_to``), so the link is emitted from the newer source node to the older
    target node. Raw-odometry offsets between each acoustic keyframe stamp and
    its matched RTAB node stamp compensate timestamp quantization.
    """
    cfg = EchoPoseGraphConfig() if config is None else config
    if int(target_node_id) <= 0 or int(source_node_id) <= 0:
        raise ValueError("RTAB node ids must be positive")
    if int(target_node_id) == int(source_node_id):
        raise ValueError("RTAB loop link needs two different node ids")
    if not (0 <= closure.target_index < len(keyframes)
            and 0 <= closure.source_index < len(keyframes)):
        raise ValueError("closure keyframe index out of range")
    poses = np.asarray(raw_poses, dtype=float)
    if poses.shape[0] != len(keyframes) or poses.shape[1] != 3:
        raise ValueError("raw_poses must match keyframes with shape (K, 3)")
    target_raw = poses[closure.target_index]
    source_raw = poses[closure.source_index]
    target_node_pose = np.asarray(target_node_raw_pose, dtype=float).reshape(3)
    source_node_pose = np.asarray(source_node_raw_pose, dtype=float).reshape(3)
    for value in (target_node_pose, source_node_pose):
        if not np.isfinite(value).all():
            raise ValueError("node raw poses must be finite")
    measurement = np.asarray(closure.measurement_pose, dtype=float).reshape(3)
    if not np.isfinite(measurement).all():
        raise ValueError("closure measurement must be finite")

    # Δ = O(node_stamp)^-1 * O(keyframe_stamp), in the raw odometry gauge.
    delta_source = compose_pose(invert_pose(source_node_pose), source_raw)
    delta_target = compose_pose(invert_pose(target_node_pose), target_raw)
    # Link from source node -> target node: T_source_node^-1 T_target_node.
    link_pose = compose_pose(
        compose_pose(delta_source, invert_pose(measurement)),
        invert_pose(delta_target),
    )
    link_pose[2] = wrap_angle(float(link_pose[2]))
    if not np.isfinite(link_pose).all():
        raise ValueError("computed RTAB link pose is non-finite")
    info = rtab_link_information(cfg)
    if not np.isfinite(info).all() or np.any(np.diag(info) <= 0.0):
        raise ValueError("RTAB link information matrix is invalid")
    return RtabLoopLink(
        from_id=int(source_node_id),
        to_id=int(target_node_id),
        type=RTAB_USER_CLOSURE_TYPE,
        pose=link_pose,
        information=info,
    )


__all__ = [
    "RTAB_USER_CLOSURE_TYPE",
    "RtabLoopLink",
    "build_rtab_loop_link",
    "nearest_node",
    "rtab_link_information",
    "rtab_link_z",
]
