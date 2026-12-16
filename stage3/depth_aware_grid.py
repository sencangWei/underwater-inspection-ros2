"""Offline projection of native occupancy into the actual flight-depth band."""

import numpy as np
from scipy.spatial import cKDTree

from volume_planner import FREE, OCCUPIED, UNKNOWN


def project_depth_band(volume, origin, normal, half_height, *, corroborate=False):
    """Conservatively intersect each native column with a tilted depth band.

    Every intersecting voxel must be known free before its column is free.
    The optional structural view marks single-layer detections unknown, not
    free. Both views keep such a hazard blocked in a fail-closed planner.
    """
    origin, normal = np.asarray(origin, float), np.asarray(normal, float)
    if (origin.shape != (3,) or normal.shape != (3,)
            or not np.isfinite(origin).all() or not np.isfinite(normal).all()
            or not np.isclose(np.linalg.norm(normal), 1.) or abs(normal[2]) <= .95
            or not np.isfinite(half_height) or half_height <= 0):
        raise ValueError('expected a finite, near-horizontal pose-aligned depth band')
    x, y, z = (v + volume.step * np.arange(n) for v, n in zip(volume.origin, volume.voxels.shape))
    slope = -normal[:2] / normal[2]
    depth = (origin[2] + slope[0] * (x + volume.step / 2 - origin[0])[:, None]
             + slope[1] * (y + volume.step / 2 - origin[1])[None, :])
    edge_margin = volume.step / 2 * np.sum(np.abs(slope))
    half = half_height / abs(normal[2]) + edge_margin
    low, high = depth - half, depth + half
    eps = volume.step * 1e-7
    intersects = ((z[None, None, :] + volume.step > low[..., None] + eps)
                  & (z[None, None, :] < high[..., None] - eps))
    complete = (low >= z[0] - eps) & (high <= z[-1] + volume.step + eps)
    seen_occupied = intersects & (volume.voxels == OCCUPIED)
    observed_free = complete & intersects.any(axis=-1) & np.all(~intersects | (volume.voxels == FREE), axis=-1)
    occupied = (np.any(seen_occupied[..., 1:] & seen_occupied[..., :-1], axis=-1)
                if corroborate else seen_occupied.any(axis=-1))
    result = np.full(volume.voxels.shape[:2], UNKNOWN, np.int8)
    result[observed_free] = FREE
    result[occupied] = OCCUPIED
    return result


def on_published_lattice(cells, native_origin, centers, step, original):
    """Transfer a depth band to same-size ROS grid cells, using area overlap.

    An occupied overlapping native cell wins, while the entire destination
    cell needs observed-free coverage to become free. A published unknown is
    not promoted to free, even when the depth projection would permit it.
    """
    if centers.shape != (*original.shape, 2) or not np.isin(original, (FREE, OCCUPIED, UNKNOWN)).all():
        raise ValueError('invalid published output lattice or occupancy values')
    units = (centers - np.asarray(native_origin)[:2]) / step
    lo = np.floor(units - .5 + 1e-6).astype(int)
    hi = np.floor(units + .5 - 1e-6).astype(int)
    all_free = np.ones(original.shape, bool)
    occupied = np.zeros(original.shape, bool)
    for ix in (lo[..., 0], hi[..., 0]):
        for iy in (lo[..., 1], hi[..., 1]):
            valid = (ix >= 0) & (iy >= 0) & (ix < cells.shape[0]) & (iy < cells.shape[1])
            all_free &= valid
            all_free[valid] &= cells[ix[valid], iy[valid]] == FREE
            occupied[valid] |= cells[ix[valid], iy[valid]] == OCCUPIED
    result = np.full(original.shape, UNKNOWN, np.int8)
    result[all_free & (original != UNKNOWN)] = FREE
    result[occupied] = OCCUPIED
    return result


def screen_unconfirmed_occupancy(original, centers, observed, confirmed, step):
    """Investigate locally unsupported hits without clearing any blocked cell.

    Abstain unless stereo produced a nearby candidate and a repeat-view
    confirmed surface in the same local neighborhood. Distances scale with
    lattice resolution and are independent of any fixture geometry.
    """
    result = original.copy()
    if not len(observed) or not len(confirmed):
        return result
    occupied = original == OCCUPIED
    xy = centers[occupied]
    raw_distance = cKDTree(observed).query(xy)[0]
    repeat_distance = cKDTree(confirmed).query(xy)[0]
    candidate = ((raw_distance <= step) & (repeat_distance > step)
                 & (repeat_distance <= 3 * step))
    result[tuple(np.argwhere(occupied)[candidate].T)] = UNKNOWN
    return result


def column_corners(centers, step, plane_origin, normal, half_height):
    """Eight corners bound a published cell across the entire tilted band."""
    horizontal = np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]])
    xy = centers[:, None, :] + horizontal * step / 2
    depth = plane_origin[2] - (xy - plane_origin[:2]) @ normal[:2] / normal[2]
    off = half_height / abs(normal[2])
    return np.concatenate((np.dstack((xy, depth - off)), np.dstack((xy, depth + off))), axis=1)


def contradicted_in_view(optical, intrinsics, measured_depth, baseline):
    """A full projected column must have a valid, deeper stereo return.

    The enclosing pixel rectangle is deliberately conservative on tilted
    columns. A blank pixel, partial view, or mere lack of a hit abstains.
    """
    fx, fy, cx, cy = intrinsics
    h, w = measured_depth.shape
    z = optical[..., 2]
    safe_z = np.where(z > 0, z, 1.)
    u = optical[..., 0] * fx / safe_z + cx
    v = optical[..., 1] * fy / safe_z + cy
    far = z.max(axis=1)
    # Same uncertainty model as the calibrated repeat-view stereo front-end.
    margin = np.clip(.055 + .5 * far**2 / (fx * baseline), .075, .19)
    lo_x = np.floor(u.min(axis=1) - 1).astype(int)
    hi_x = np.ceil(u.max(axis=1) + 1).astype(int)
    lo_y = np.floor(v.min(axis=1) - 1).astype(int)
    hi_y = np.ceil(v.max(axis=1) + 1).astype(int)
    in_frame = ((z.min(axis=1) > 0) & (lo_x >= 0) & (lo_y >= 0)
                & (hi_x < w) & (hi_y < h))
    votes = np.zeros(len(optical), bool)
    for k in np.flatnonzero(in_frame):
        patch = measured_depth[lo_y[k]:hi_y[k] + 1, lo_x[k]:hi_x[k] + 1]
        votes[k] = np.min(patch) > far[k] + margin[k]
    return votes
