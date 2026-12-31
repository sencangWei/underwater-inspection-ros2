"""Fuse RTAB-Map and Echo SE(2) map-to-odom correction estimates.

Both corrections map the same admitted odometry frame into the canonical map
frame (initially coincident with odometry).  They are estimates of the same
rigid correction, not two transforms to compose; this module blends them with
a configurable Echo weight and resolves large disagreements conservatively by
selecting the source closest to the previous accepted correction.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
from typing import Sequence

import numpy as np

from .echo_pose_graph import compose_pose, invert_pose, wrap_angle


@dataclass(frozen=True, slots=True)
class MapFusionConfig:
    echo_weight: float = 0.5
    max_discrepancy_translation_m: float = 0.15
    max_discrepancy_rotation_rad: float = 0.03
    max_source_translation_m: float = 0.4
    max_source_rotation_rad: float = 0.05
    max_source_step_translation_m: float = 0.05
    max_source_step_rotation_rad: float = 0.03
    # Verified global Echo relocalization may exceed the conservative
    # source/discrepancy gates and then wins over the RTAB correction.
    trusted_echo_relocalization: bool = False

    def __post_init__(self) -> None:
        if not isfinite(self.echo_weight) or not 0.0 <= self.echo_weight <= 1.0:
            raise ValueError("echo_weight must be in [0, 1]")
        for name, value in (
            ("max_discrepancy_translation_m", self.max_discrepancy_translation_m),
            ("max_discrepancy_rotation_rad", self.max_discrepancy_rotation_rad),
            ("max_source_translation_m", self.max_source_translation_m),
            ("max_source_rotation_rad", self.max_source_rotation_rad),
            ("max_source_step_translation_m", self.max_source_step_translation_m),
            ("max_source_step_rotation_rad", self.max_source_step_rotation_rad),
        ):
            if not isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive")


@dataclass(frozen=True, slots=True)
class MapFusionResult:
    pose: np.ndarray
    source: str
    rtab_pose: np.ndarray | None
    echo_pose: np.ndarray | None
    discrepancy_translation_m: float | None
    discrepancy_rotation_rad: float | None


def _pose(value: Sequence[float], name: str) -> np.ndarray:
    pose = np.asarray(value, dtype=float).reshape(3)
    if not np.isfinite(pose).all():
        raise ValueError(f"{name} must be finite")
    return pose.copy()


def _within_source_gate(pose: np.ndarray, config: MapFusionConfig) -> bool:
    return bool(
        np.linalg.norm(pose[:2]) <= config.max_source_translation_m
        and abs(wrap_angle(float(pose[2]))) <= config.max_source_rotation_rad
    )


def _distance_to_reference(pose: np.ndarray, reference: np.ndarray) -> float:
    return float(
        np.linalg.norm(pose[:2] - reference[:2])
        + 0.5 * abs(wrap_angle(float(pose[2] - reference[2])))
    )


def fuse_map_to_odom(
    rtab_pose: Sequence[float] | None,
    echo_pose: Sequence[float] | None,
    config: MapFusionConfig | None = None,
    *, echo_relocalized: bool = False,
) -> MapFusionResult:
    """Return one canonical ``map -> odom`` SE(2) pose."""
    cfg = MapFusionConfig() if config is None else config
    rtab = None if rtab_pose is None else _pose(rtab_pose, "rtab_pose")
    echo = None if echo_pose is None else _pose(echo_pose, "echo_pose")
    if rtab is None and echo is None:
        raise ValueError("at least one of rtab_pose and echo_pose is required")
    if rtab is not None and not _within_source_gate(rtab, cfg):
        rtab = None
    # Enabling search is not evidence that this particular correction
    # came from an accepted relocalization.
    trusted = cfg.trusted_echo_relocalization and echo_relocalized
    if (echo is not None and not trusted
            and not _within_source_gate(echo, cfg)):
        echo = None
    if rtab is None and echo is None:
        raise ValueError("both source poses exceeded the plausibility gate")
    if echo is None:
        return MapFusionResult(
            pose=rtab, source="rtab_only", rtab_pose=rtab.copy(),
            echo_pose=None, discrepancy_translation_m=None,
            discrepancy_rotation_rad=None)
    if rtab is None:
        if float(cfg.echo_weight) == 0.0 and not cfg.trusted_echo_relocalization:
            raise ValueError("echo_weight=0 requires a valid rtab pose")
        return MapFusionResult(
            pose=echo, source="echo_only", rtab_pose=None,
            echo_pose=echo.copy(), discrepancy_translation_m=None,
            discrepancy_rotation_rad=None)

    delta = compose_pose(invert_pose(rtab), echo)
    discrepancy_translation = float(np.linalg.norm(delta[:2]))
    discrepancy_rotation = float(abs(wrap_angle(float(delta[2]))))
    disagreement = (discrepancy_translation > cfg.max_discrepancy_translation_m
                    or discrepancy_rotation > cfg.max_discrepancy_rotation_rad)
    if float(cfg.echo_weight) == 0.0:
        if trusted and disagreement:
            # A verified global Echo relocalization overrides the RTAB-only
            # correction when the two disagree.
            return MapFusionResult(
                pose=echo, source="trusted_echo_selected", rtab_pose=rtab.copy(),
                echo_pose=echo.copy(),
                discrepancy_translation_m=discrepancy_translation,
                discrepancy_rotation_rad=discrepancy_rotation)
        # Weight 0 explicitly means "RTAB-only": do not let an Echo
        # disagreement select/contaminate the canonical map->odom correction.
        return MapFusionResult(
            pose=rtab, source="rtab_only", rtab_pose=rtab.copy(),
            echo_pose=echo.copy(), discrepancy_translation_m=discrepancy_translation,
            discrepancy_rotation_rad=discrepancy_rotation)
    if disagreement:
        if trusted:
            return MapFusionResult(
                pose=echo, source="trusted_echo_selected", rtab_pose=rtab.copy(),
                echo_pose=echo.copy(),
                discrepancy_translation_m=discrepancy_translation,
                discrepancy_rotation_rad=discrepancy_rotation)
        # When the sources disagree, keep the more conservative (smaller)
        # correction relative to the initial map/odometry coincidence.
        d_rtab = _distance_to_reference(rtab, np.zeros(3))
        d_echo = _distance_to_reference(echo, np.zeros(3))
        chosen = echo if d_echo < d_rtab else rtab
        return MapFusionResult(
            pose=chosen,
            source=("discrepancy_echo_selected" if chosen is echo
                    else "discrepancy_rtab_selected"),
            rtab_pose=rtab.copy(), echo_pose=echo.copy(),
            discrepancy_translation_m=discrepancy_translation,
            discrepancy_rotation_rad=discrepancy_rotation)

    weight = float(cfg.echo_weight)
    yaw = wrap_angle(float(rtab[2]) + weight * wrap_angle(float(echo[2] - rtab[2])))
    fused = np.array([
        (1.0 - weight) * float(rtab[0]) + weight * float(echo[0]),
        (1.0 - weight) * float(rtab[1]) + weight * float(echo[1]),
        yaw,
    ], dtype=float)
    return MapFusionResult(
        pose=fused, source="fused", rtab_pose=rtab.copy(), echo_pose=echo.copy(),
        discrepancy_translation_m=discrepancy_translation,
        discrepancy_rotation_rad=discrepancy_rotation)


__all__ = ["MapFusionConfig", "MapFusionResult", "fuse_map_to_odom"]
