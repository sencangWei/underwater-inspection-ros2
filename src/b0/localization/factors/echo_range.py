"""Reference Echo beam-to-landmark range factor.

This is the localization end of the Echo vertical slice.  It reproduces the
association and scalar range residual of the existing SVIn2 Echo path in
plain Python so the contracts can be exercised without Stonefish or Ceres.
It is a reference/golden plugin, not yet the online SVIn2 solver.
"""

from __future__ import annotations

from collections.abc import Sequence
from math import atan2, cos, sin

import numpy as np
from scipy.spatial.transform import Rotation

from b0.contracts import EchoRangeConfig, SonarRangeResidual, SonarScan


class EchoRangeFactorPlugin:
    """Associate Echo beams with world landmarks and return range residuals."""

    name = "echo_range"

    def __init__(self, config: EchoRangeConfig | None = None) -> None:
        self.config = EchoRangeConfig() if config is None else config

    def evaluate(
        self,
        scan: SonarScan,
        *,
        pose_position_m: Sequence[float],
        pose_orientation_xyzw: Sequence[float],
        landmark_ids: Sequence[int],
        landmark_positions_m: Sequence[Sequence[float]],
    ) -> tuple[SonarRangeResidual, ...]:
        if scan.profile is None:
            raise ValueError("Echo factor requires a scan with a SensorProfile")
        pose_pos = np.asarray(pose_position_m, dtype=float)
        landmark_ids_arr = np.asarray(landmark_ids, dtype=object)
        landmarks = np.asarray(landmark_positions_m, dtype=float)
        if pose_pos.shape != (3,):
            raise ValueError("pose_position_m must have shape (3,)")
        quat = np.asarray(pose_orientation_xyzw, dtype=float)
        if quat.shape != (4,) or abs(float(np.linalg.norm(quat)) - 1.0) > 1e-3:
            raise ValueError("pose_orientation_xyzw must be a unit quaternion")
        if landmarks.size == 0:
            return ()
        if landmarks.ndim != 2 or landmarks.shape[1] != 3:
            raise ValueError("landmark_positions_m must have shape (N, 3)")
        if len(landmark_ids_arr) != landmarks.shape[0]:
            raise ValueError("landmark_ids and landmark_positions_m length mismatch")

        world_to_body = Rotation.from_quat(quat).as_matrix().T
        mount = np.asarray(scan.profile.mount_xyz_m, dtype=float)
        body_landmarks = (landmarks - pose_pos[None, :]) @ world_to_body.T - mount[None, :]
        predicted_ranges = np.linalg.norm(body_landmarks, axis=1)
        predicted_azimuth = np.arctan2(body_landmarks[:, 1], body_landmarks[:, 0])
        predicted_elevation = np.arctan2(
            body_landmarks[:, 2], np.hypot(body_landmarks[:, 0], body_landmarks[:, 1]))

        cfg = self.config
        residuals: list[SonarRangeResidual] = []
        for beam_index in range(scan.n_beams):
            measured = float(scan.ranges_m[beam_index])
            if not np.isfinite(measured):
                continue
            if float(scan.intensities[beam_index]) < cfg.min_intensity:
                continue
            if measured > cfg.max_range_m:
                continue
            beam_az = float(scan.azimuth_rad[beam_index])
            beam_el = float(scan.elevation_rad[beam_index])
            best_score = float("inf")
            second_score = float("inf")
            best_index = -1
            for li in range(landmarks.shape[0]):
                radial = abs(predicted_ranges[li] - measured) / cfg.range_gate_m
                if radial > 1.0:
                    continue
                az_delta = _wrap_angle(float(predicted_azimuth[li]) - beam_az)
                azimuth = abs(az_delta) / cfg.half_azimuth_rad
                if azimuth > 1.0:
                    continue
                elevation = abs(float(predicted_elevation[li]) - beam_el) / cfg.half_elevation_rad
                if elevation > 1.0:
                    continue
                score = radial * radial + azimuth * azimuth + elevation * elevation
                if score < best_score:
                    second_score = best_score
                    best_score = score
                    best_index = li
                elif score < second_score:
                    second_score = score
            if best_index < 0 or second_score - best_score < 1e-9:
                continue
            predicted = float(predicted_ranges[best_index])
            residuals.append(SonarRangeResidual(
                beam_index=beam_index,
                landmark_id=int(landmark_ids_arr[best_index]),
                measured_range_m=measured,
                predicted_range_m=predicted,
                residual_m=measured - predicted,
                score=float(best_score),
            ))
        return tuple(residuals)


def _wrap_angle(angle: float) -> float:
    return atan2(sin(angle), cos(angle))
