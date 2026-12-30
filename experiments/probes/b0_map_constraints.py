"""Offline B0 graph checks for continuous tracking with pressure-referenced odometry.

Do not apply the odometry check during lost-track recovery. This probe is not
imported by the live stack. RTAB link displacements must share a world Z axis.
"""

import numpy as np

from b0.localization import echo_pose_graph as echo


def echo_ok(unique, measurement, raw, cfg):
    """Compare two relative poses expressed in the same target keyframe."""
    return bool(
        unique >= cfg.icp_min_inliers
        and np.linalg.norm(measurement[:2] - raw[:2]) <= cfg.loop_max_translation_correction_m
        and abs(echo.wrap_angle(float(measurement[2] - raw[2]))) <= cfg.loop_max_rotation_correction_rad
    )


def visual_ok(typ, dz, pressure_dz):
    """RTAB global and spatial closures only. A planar user link has no measured Z."""
    return typ not in (1, 2) or abs(dz - pressure_dz) <= 0.30


class CheckedEchoGraph(echo.EchoPoseGraphOnline):
    """Quarantine unsupported winners before adding a strong relocalization edge."""

    def _verify_reloc_candidate(self, k, candidate, old, max_translation):
        edge = super()._verify_reloc_candidate(k, candidate, old, max_translation)
        if edge is None:
            return None
        j = edge.target_index
        points = echo.transform_points(edge.measurement_pose, self._keyframes[k].points_xy_m)
        distance, index = self._targets[j].tree.query(
            points, distance_upper_bound=self.config.reloc_verify_gate_m)
        unique = len(np.unique(index[np.isfinite(distance)]))
        raw = echo.compose_pose(echo.invert_pose(self._raw_poses[j]), self._raw_poses[k])
        if echo_ok(unique, edge.measurement_pose, raw, self.config):
            return edge
        return None
