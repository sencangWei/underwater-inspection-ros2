"""Project native Stonefish 1.6 MSIS single beams as planar echo candidates."""

from copy import deepcopy
import math
from struct import pack
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation


BEAM_FRAME = "bluerov2/msis"
# Reviewed simulated detector, not Ping360 hardware calibration. See the
# native_detector and scan sections of phase2/msis-repeat-scan-20261208/
# solver/frozen-policy.json and the source scenario's MSIS specs/settings.
BEARING_STEP_DEG = 0.9
FAR_M, NEAR_M = 20.0, 0.75
RANGE_GRID = np.linspace(FAR_M, NEAR_M, 500)
DETECTOR_RANGE_LIMIT_M = 8.0
MIN_INTENSITY_U8 = 18
MIN_RUN_BINS = 3


def sonar_mount(scene_path):
    """Return the scene's body-to-beam translation and basis for static TF.

    Stonefish stores an optical origin with z forward and x right.
    The native single-beam scan instead uses x forward, y right, z down.
    """
    sonar = ElementTree.parse(scene_path).find(".//sensor[@name='msis'][@type='msis']")
    if sonar is None or sonar.find("link[@name='base_link']") is None:
        raise ValueError("MSIS requires a base_link mount in the run's scene snapshot")
    origin = sonar.find("origin")
    if origin is None:
        raise ValueError("Missing MSIS mount origin")
    xyz, rpy = (np.array([float(v) for v in origin.get(key, "").split()]) for key in ("xyz", "rpy"))
    if any(vec.shape != (3,) or not np.isfinite(vec).all() for vec in (xyz, rpy)):
        raise ValueError("Invalid MSIS mount")
    return xyz, Rotation.from_euler("xyz", rpy).as_matrix()[:, [2, 0, 1]]


def project_msis_beam(scan):
    """Return (XYZ or None, status) for one actual native beam.

    LaserScan here holds a descending *range* grid at one bearing. Neither
    elevation nor free-space clearance is observed by this projection.
    """
    stamp = scan.header.stamp
    angle = scan.angle_min
    if (scan.header.frame_id != BEAM_FRAME or stamp.sec < 0
            or not 0 <= stamp.nanosec < 1_000_000_000
            or (stamp.sec == 0 and stamp.nanosec == 0) or not math.isfinite(angle)
            or angle != scan.angle_max or scan.angle_increment != 0 or scan.time_increment != 0):
        return None, "invalid_native_beam_header"
    degrees = math.degrees(angle)
    if not math.isfinite(degrees) or not -181.0 <= degrees <= 181.0:
        return None, "invalid_native_bearing"
    index = round(degrees / BEARING_STEP_DEG)
    if not -200 <= index <= 199 or abs(index * BEARING_STEP_DEG - degrees) > 1e-4:
        return None, "invalid_native_bearing"

    ranges = np.asarray(scan.ranges)
    intensity = np.asarray(scan.intensities)
    if (scan.range_min != NEAR_M or scan.range_max != FAR_M
            or ranges.shape != RANGE_GRID.shape or intensity.shape != ranges.shape
            or not np.allclose(ranges, RANGE_GRID, rtol=0, atol=3e-6)
            or not np.isfinite(intensity).all() or np.any(intensity != np.floor(intensity))
            or np.any(intensity < 0) or np.any(intensity > 255)):
        return None, "invalid_native_beam"

    active = np.flatnonzero((ranges <= DETECTOR_RANGE_LIMIT_M) & (intensity >= MIN_INTENSITY_U8))
    groups = [g for g in np.split(active, np.flatnonzero(np.diff(active) != 1) + 1)
              if g.size >= MIN_RUN_BINS]
    if len(groups) != 1:
        return None, "multiple_supported_peaks" if groups else "no_supported_near_peak"
    group = groups[0]
    if group[0] == 0 or group[-1] == intensity.size - 1 or ranges[group[0]-1] > DETECTOR_RANGE_LIMIT_M:
        return None, "peak_cluster_clipped"
    peaks = group[intensity[group] == intensity[group].max()]
    if len(peaks) != 1:
        return None, "peak_maximum_tied"
    distance = float(ranges[peaks[0]])
    return (distance * math.cos(angle), distance * math.sin(angle), 0.0), "accepted_candidate_only"


def beam_to_cloud(scan):
    """Return (PointCloud2 or None, status), without retiming or accumulating."""
    from sensor_msgs.msg import PointCloud2, PointField

    point, status = project_msis_beam(scan)
    if point is None:
        return None, status
    fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(("x", "y", "z"))]
    return PointCloud2(header=deepcopy(scan.header), height=1, width=1, fields=fields, is_bigendian=False,
                       point_step=12, row_step=12, data=pack("<fff", *point), is_dense=True), status
