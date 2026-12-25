"""Pure planning-volume fusion helpers used by the offline fuse_* tools."""

from bisect import bisect_right
from pathlib import Path
import sqlite3

import numpy as np
from scipy.ndimage import label
from scipy.spatial.transform import Rotation

from .fls_free import MARGIN_M, SUSPECT
from .sonar_cloud import fls_peaks
from .volume import CertifiedSpace, FREE, OCCUPIED, UNKNOWN


def bag_database(path):
    path = Path(path)
    if path.is_dir():
        databases = sorted(path.glob('*.db3'))
        if len(databases) != 1:
            raise ValueError(f'expected exactly one .db3 bag in {path}')
        return databases[0]
    if not path.is_file():
        raise ValueError(f'missing bag database {path}')
    return path


def read_rows(database, topics):
    con = sqlite3.connect(f'file:{database}?mode=ro', uri=True)
    try:
        marks = ','.join('?' for _ in topics)
        return con.execute(
            f'SELECT t.name, m.timestamp, m.data FROM messages m '
            f'JOIN topics t ON m.topic_id = t.id '
            f'WHERE t.name IN ({marks}) ORDER BY m.timestamp ASC',
            tuple(topics)).fetchall()
    finally:
        con.close()


def extract_fls_image(msg, spec):
    tick = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    if (msg.header.frame_id != spec.frame or tick <= 0
            or msg.encoding not in ('mono8', '8UC1')
            or (msg.width, msg.height) != (spec.beams, spec.bins)
            or msg.step < spec.beams or len(msg.data) != spec.bins * msg.step):
        raise ValueError('invalid original-stamp FLS header or layout')
    return tick, np.frombuffer(msg.data, dtype=np.uint8).reshape(spec.bins, msg.step)[:, :spec.beams]


def scan_peaks(msg, spec, directions, min_peak):
    """Return local peak points and strengths above ``min_peak`` for one image."""
    points, strength = fls_peaks(msg, spec, directions)
    keep = strength >= min_peak
    return points[keep], strength[keep]


def no_return_limits(image, max_range, spec):
    # Beams with no echo above the suspect threshold are treated as free only
    # up to a conservative short range. This keeps unknown water beyond that
    # range, while close-range no-return rays can still fill the traversed tube.
    near_first = image[::-1]
    no_echo = (near_first < SUSPECT).all(axis=0)
    limits = np.zeros(spec.beams, dtype=float)
    limit = max_range - MARGIN_M
    if limit > spec.range_min:
        limits[1:-1] = np.where(no_echo[1:-1], limit, 0.)
    return limits


def lookup_transform(times, transforms, stamp):
    i = bisect_right(times, stamp) - 1
    if i < 0:
        return np.zeros(3), Rotation.identity(), False
    translation, rotation = transforms[i]
    return translation, rotation, True


def carve_frame(origin_ned, directions_ned, limits, volume, sample_step, free_votes_flat, min_range):
    if not len(limits):
        return 0, 0
    max_s = int(np.ceil((float(limits.max()) - min_range) / sample_step))
    if max_s <= 0:
        return 0, 0
    s = min_range + np.arange(max_s, dtype=float) * sample_step
    points = origin_ned[None, None, :] + directions_ned[:, None, :] * s[None, :, None]
    cells = np.floor((points - volume.origin) / volume.step).astype(np.int64)
    valid = s[None, :] < limits[:, None]
    shape = np.asarray(volume.voxels.shape)
    inside = valid & ((cells >= 0) & (cells < shape)).all(axis=2)
    clipped = np.clip(cells, 0, shape - 1)
    flat = ((clipped[..., 0] * shape[1] + clipped[..., 1]) * shape[2] + clipped[..., 2])
    occupied = (volume.voxels == OCCUPIED).ravel()
    blocked = occupied[flat] & inside
    has_block = blocked.any(axis=1)
    first_block = np.where(has_block, blocked.argmax(axis=1), max_s)
    keep = inside & (np.arange(max_s)[None, :] < first_block[:, None])
    keys = flat[keep]
    if not len(keys):
        return int(valid.sum()), 0
    unique = np.unique(keys)
    np.add.at(free_votes_flat, unique, 1)
    return int(valid.sum()), int(len(unique))


def union_metrics(safe, volume, min_depth, max_depth):
    lo = max(0, int(round((min_depth - volume.origin[2]) / volume.step)))
    hi = min(volume.voxels.shape[2], int(round((max_depth - volume.origin[2]) / volume.step)))
    mask = safe[:, :, lo:hi].any(axis=2)
    labels, count = label(mask, structure=np.ones((3, 3), dtype=int))
    sizes = sorted((int(v) for v in np.bincount(labels.ravel())[1:]), reverse=True)
    return dict(union_cells=int(mask.sum()), components=int(count),
                largest_component=sizes[0] if sizes else 0)


def evaluate(volume, clearance, min_depth, max_depth):
    cert = CertifiedSpace(volume, clearance)
    result = dict(certified_voxels=int(cert.safe.sum()),
                  free=int((volume.voxels == FREE).sum()),
                  occupied=int((volume.voxels == OCCUPIED).sum()),
                  unknown=int((volume.voxels == UNKNOWN).sum()))
    result.update(union_metrics(cert.safe, volume, min_depth, max_depth))
    return result


def occ_points(volume):
    return volume.origin + (np.argwhere(volume.voxels == OCCUPIED) + .5) * volume.step


def find_shift(volume, base_tree, step):
    pts = occ_points(volume)
    if not len(pts):
        raise ValueError('source volume has no occupied voxels for alignment')
    coarse = []
    for dx in range(-30, 31, 2):
        for dy in range(-30, 31, 2):
            for dz in range(-12, 13, 2):
                shifted = pts + np.array([dx, dy, dz]) * step
                d, _ = base_tree.query(shifted, workers=-1)
                coarse.append((int((d < 0.12).sum()), dx, dy, dz))
    coarse.sort(reverse=True)
    _, bx, by, bz = coarse[0]
    fine = []
    for dx in range(bx - 2, bx + 3):
        for dy in range(by - 2, by + 3):
            for dz in range(bz - 2, bz + 3):
                shifted = pts + np.array([dx, dy, dz]) * step
                d, _ = base_tree.query(shifted, workers=-1)
                fine.append((int((d < 0.08).sum()), -round(float(d.mean()), 6), dx, dy, dz))
    fine.sort(reverse=True)
    return fine[0][2:], dict(best_coarse=coarse[0], best_fine=fine[0], fine_metric='max points<0.08m then min mean distance')


__all__ = [
    "bag_database",
    "carve_frame",
    "evaluate",
    "extract_fls_image",
    "find_shift",
    "lookup_transform",
    "no_return_limits",
    "occ_points",
    "read_rows",
    "scan_peaks",
    "union_metrics",
]
