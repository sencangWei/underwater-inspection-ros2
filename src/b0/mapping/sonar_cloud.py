"""Pure sonar scan decoding, pose association and cloud integration helpers.

No ROS imports here: the online cloud node and legacy scripts pass ROS-like
image messages with ``header.stamp``/``encoding``/``width``/``height``/``step``/
``data`` attributes.  Sensor geometry comes from the caller's ``FlsSpec``-like
object from ``configs/sensors``.
"""

from bisect import bisect_left

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


DEFAULT_MIN_PEAK = 18.0
DEFAULT_MAX_GAP_NS = 220_000_000
DEFAULT_VOXEL_M = 0.06
_FLIP = np.diag([1.0, -1.0, -1.0])


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def fan_directions(beams, fan):
    """Local FLS fan directions matching Stonefish's <=20 deg pinhole subviews."""
    views = int(np.ceil(fan / 20.))
    width = int(np.floor(beams / views + .5))
    widths = [width] * (views - 1) + [beams - width * (views - 1)]
    wide = max(widths)
    half = np.deg2rad(fan * wide / beams / 2.)
    edge = -np.deg2rad(fan / 2.)
    angles = []
    for n in widths:
        angles.extend(edge + half + np.arctan(((np.arange(n) + .5) * 2. / wide - 1.) * np.tan(half)))
        edge += np.deg2rad(fan * n / beams)
    a = np.asarray(angles)
    return np.column_stack((np.sin(a), np.zeros(beams), np.cos(a)))


def fls_peaks(msg, spec, directions=None):
    """Return local FLS peak points and per-beam strength for one image message."""
    if directions is None:
        directions = fan_directions(spec.beams, spec.horizontal_fov)
    if (msg.header.frame_id != spec.frame or _stamp_ns(msg.header.stamp) <= 0
            or msg.encoding not in ('mono8', '8UC1')
            or (msg.width, msg.height) != (spec.beams, spec.bins)
            or msg.step < spec.beams or len(msg.data) != spec.bins * msg.step):
        raise ValueError('invalid original-stamp FLS header or layout')
    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(spec.bins, msg.step)[:, :spec.beams]
    peak = image.argmax(axis=0)
    ranges = spec.range_min + (spec.bins - 1 - peak + .5) * (spec.range_max - spec.range_min) / spec.bins
    return directions * ranges[:, None], image[peak, np.arange(spec.beams)]


def decode_fls(msg, spec, directions=None, *, min_peak=DEFAULT_MIN_PEAK):
    points, strength = fls_peaks(msg, spec, directions)
    return points[strength >= min_peak]


def pose_values(translation, orientation):
    p = np.array((translation.x, translation.y, translation.z))
    q = np.array((orientation.x, orientation.y, orientation.z, orientation.w))
    if not np.isfinite(p).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.) > .001:
        raise ValueError('invalid pose')
    return p, Rotation.from_quat(q)


def pose_at(poses, tick, *, max_gap_ns=DEFAULT_MAX_GAP_NS):
    """Exact or bounded two-sided association. Never extrapolate."""
    times = list(poses)
    i = bisect_left(times, tick)
    if i < len(times) and times[i] == tick:
        return *poses[tick], (tick, tick)
    if i == 0 or i == len(times) or times[i] - times[i - 1] > max_gap_ns:
        return None
    lo, hi = times[i - 1], times[i]
    p, r = poses[lo]
    p2, r2 = poses[hi]
    f = (tick - lo) / (hi - lo)
    rotation = Slerp([0., 1.], Rotation.from_quat([r.as_quat(), r2.as_quat()]))(f)
    return (1. - f) * p + f * p2, rotation, (lo, hi)


def downsample_into(voxels, xyz, voxel_m=DEFAULT_VOXEL_M):
    for key, p in zip(np.floor(xyz / voxel_m).astype(np.int64), xyz):
        # Retain an actual measured endpoint, not a voxel center or surface fill.
        voxels.setdefault(tuple(key), p)


def scan_body_points(scan):
    """Body-FLU points (relative to the sensor phase centre) from a SonarScan."""
    valid = scan.valid_mask
    az = scan.azimuth_rad[valid]
    el = scan.elevation_rad[valid]
    rng = scan.ranges_m[valid]
    directions = np.column_stack((
        np.cos(el) * np.cos(az),
        np.cos(el) * np.sin(az),
        np.sin(el),
    ))
    return directions * rng[:, None]


def scan_matches_spec(scan, spec):
    """True when a received SonarScan describes the scene sensor ``spec``."""
    profile = scan.profile
    if profile is None or profile.sensor_id != spec.sensor_id:
        return False
    if scan.frame_id != profile.frame_id:
        return False
    if (profile.beams, profile.bins) != (spec.beams, spec.bins):
        return False
    for got, want in (
            (profile.horizontal_fov_rad, np.deg2rad(spec.horizontal_fov)),
            (profile.vertical_fov_rad, np.deg2rad(spec.vertical_fov)),
            (profile.range_min_m, spec.range_min),
            (profile.range_max_m, spec.range_max)):
        if got is None or not np.isclose(float(got), float(want), atol=1e-6):
            return False
    mount_xyz = _FLIP @ np.asarray(spec.xyz, dtype=float)
    if not np.allclose(np.asarray(profile.mount_xyz_m, dtype=float), mount_xyz, atol=1e-5):
        return False
    mount_rot = _FLIP @ Rotation.from_euler('xyz', spec.rpy).as_matrix()
    return np.allclose(Rotation.from_euler('xyz', profile.mount_rpy_rad).as_matrix(),
                       mount_rot, atol=1e-5)


__all__ = [
    "DEFAULT_MAX_GAP_NS",
    "DEFAULT_MIN_PEAK",
    "DEFAULT_VOXEL_M",
    "decode_fls",
    "downsample_into",
    "fan_directions",
    "fls_peaks",
    "pose_at",
    "pose_values",
    "scan_body_points",
    "scan_matches_spec",
]
