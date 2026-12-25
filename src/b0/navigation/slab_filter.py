"""Pure 2-D projection and cell-support filters for live 3-D obstacle slabs."""
import math

import numpy as np


def _projection_box(x, y, s, shape, origin, res):
    height, width = int(shape[0]), int(shape[1])
    origin_x, origin_y = float(origin[0]), float(origin[1])
    half = max(float(s) * 0.5, res * 0.5)
    ix0 = int(math.floor((float(x) - half - origin_x) / res))
    ix1 = int(math.ceil((float(x) + half - origin_x) / res))
    iy0 = int(math.floor((float(y) - half - origin_y) / res))
    iy1 = int(math.ceil((float(y) + half - origin_y) / res))
    if ix1 <= 0 or iy1 <= 0 or ix0 >= width or iy0 >= height:
        return None
    ix0 = max(0, ix0); iy0 = max(0, iy0)
    ix1 = min(width, max(ix0 + 1, ix1))
    iy1 = min(height, max(iy0 + 1, iy1))
    if ix0 >= ix1 or iy0 >= iy1:
        return None
    return iy0, iy1, ix0, ix1


def radius_outlier_filter(rows, radius_m, min_neighbors, passes=1):
    """Drop sparse 3-D slab leaves with too few neighbours within radius_m.

    This is the 3-D counterpart of a lidar radius-outlier-removal filter:
    coherent obstacle surfaces stay, while diffuse suspended-particle points
    are removed before 2-D projection.
    """
    radius_m = float(radius_m)
    min_neighbors = int(min_neighbors)
    passes = int(passes)
    if radius_m < 0. or min_neighbors < 0 or passes < 0:
        raise ValueError('invalid radius-outlier filter parameters')
    kept = list(rows)
    if radius_m == 0. or min_neighbors == 0 or passes == 0:
        return kept
    from scipy.spatial import cKDTree
    for _ in range(passes):
        if len(kept) <= min_neighbors:
            return []
        xyz = np.asarray([row[:3] for row in kept], dtype=float)
        tree = cKDTree(xyz)
        counts = tree.query_ball_point(xyz, radius_m, return_length=True) - 1
        kept = [row for row, count in zip(kept, counts)
                if int(count) >= min_neighbors]
    return kept


def project_leaf_counts(rows, shape, origin, res):
    """Count slab leaves projected into each base-grid cell."""
    counts = np.zeros((int(shape[0]), int(shape[1])), dtype=np.uint16)
    for row in rows:
        x, y, _z, s = row[:4]
        box = _projection_box(x, y, s, shape, origin, res)
        if box is not None:
            iy0, iy1, ix0, ix1 = box
            counts[iy0:iy1, ix0:ix1] += 1
    return counts


def project_leaf_max_metric(rows, shape, origin, res, metric_index=4):
    """Project a per-leaf metric, keeping the maximum value in each cell."""
    metric = np.full((int(shape[0]), int(shape[1])), -np.inf, dtype=np.float64)
    for row in rows:
        x, y, _z, s = row[:4]
        box = _projection_box(x, y, s, shape, origin, res)
        if box is not None:
            iy0, iy1, ix0, ix1 = box
            value = float(row[metric_index])
            np.maximum(metric[iy0:iy1, ix0:ix1], value,
                       out=metric[iy0:iy1, ix0:ix1])
    return metric


def _neighbor_count(mask):
    h, w = mask.shape
    p = np.pad(mask.astype(np.uint8), 1)
    total = np.zeros((h, w), dtype=np.uint8)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy == 0 and dx == 0:
                continue
            total += p[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
    return total


def _components(mask):
    h, w = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    comps = []
    for sy, sx in zip(*np.nonzero(mask)):
        if visited[sy, sx]:
            continue
        stack = [(int(sy), int(sx))]
        visited[sy, sx] = True
        comp = []
        while stack:
            y, x = stack.pop()
            comp.append((y, x))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    ny, nx = y + dy, x + dx
                    if (0 <= ny < h and 0 <= nx < w and mask[ny, nx]
                            and not visited[ny, nx]):
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        comps.append(comp)
    return comps


def filter_slab_mask(counts, min_cell_leaves=1, min_neighbors=0, min_component_cells=1,
                     static_distance_m=None, static_consistency_m=0.0,
                     static_min_component_cells=1, static_fraction_threshold=None):
    """Keep dense, locally supported, non-speckle obstacle cells.

    A cell enters the frame mask when it accumulates at least
    ``min_cell_leaves`` projected leaves, has at least ``min_neighbors``
    occupied 8-neighbours, and belongs to an 8-connected component of at least
    ``min_component_cells`` cells.

    ``static_distance_m`` optionally holds each cell's maximum leaf distance to
    the static occupied volume. Components smaller than
    ``static_min_component_cells`` whose leaves all lie within
    ``static_consistency_m`` of static occupancy are treated as residual/ghost
    static leakage and dropped. If ``static_fraction_threshold`` is set, any
    component with at least that fraction of cells inside the static shell is
    also dropped as a larger residual cloud, while open-water dynamic obstacle
    components keep a low static fraction and survive.
    """
    min_cell_leaves = int(min_cell_leaves)
    min_neighbors = int(min_neighbors)
    min_component_cells = int(min_component_cells)
    static_consistency_m = float(static_consistency_m)
    static_min_component_cells = int(static_min_component_cells)
    if static_fraction_threshold is not None:
        static_fraction_threshold = float(static_fraction_threshold)
        if not 0. < static_fraction_threshold <= 1.:
            raise ValueError('static_fraction_threshold must be in (0, 1]')
    if min_cell_leaves < 1:
        raise ValueError('min_cell_leaves must be >= 1')
    if min_neighbors < 0:
        raise ValueError('min_neighbors must be >= 0')
    if min_component_cells < 1:
        raise ValueError('min_component_cells must be >= 1')
    if static_consistency_m < 0.:
        raise ValueError('static_consistency_m must be >= 0')
    if static_min_component_cells < 1:
        raise ValueError('static_min_component_cells must be >= 1')
    mask = np.asarray(counts) >= min_cell_leaves
    if min_neighbors > 0:
        mask &= _neighbor_count(mask) >= min_neighbors
    static_distance = None if static_distance_m is None else np.asarray(static_distance_m)
    if static_distance is not None and static_distance.shape != mask.shape:
        raise ValueError('static_distance_m shape must match counts')
    kept = np.zeros_like(mask, dtype=bool)
    for comp in _components(mask):
        if len(comp) < min_component_cells:
            continue
        if static_distance is not None:
            if (len(comp) < static_min_component_cells
                    and all(static_distance[y, x] <= static_consistency_m for y, x in comp)):
                continue
            if static_fraction_threshold is not None:
                static_fraction = (sum(1 for y, x in comp
                                       if static_distance[y, x] <= static_consistency_m)
                                   / len(comp))
                if static_fraction >= static_fraction_threshold:
                    continue
        for y, x in comp:
            kept[y, x] = True
    return kept


def confirm_slab_mask(history, confirm_frames, require_current=True):
    """Temporal vote over recent frame masks, optionally gated by current frame."""
    if not history:
        return None
    votes = np.sum(history, axis=0)
    confirmed = votes >= int(confirm_frames)
    if require_current:
        confirmed &= history[-1]
    return confirmed


__all__ = [
    "confirm_slab_mask",
    "filter_slab_mask",
    "project_leaf_counts",
    "project_leaf_max_metric",
    "radius_outlier_filter",
]
