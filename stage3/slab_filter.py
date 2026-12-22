"""Pure 2-D projection and cell-support filters for live 3-D obstacle slabs."""
import math

import numpy as np


def project_leaf_counts(rows, shape, origin, res):
    """Count slab leaves projected into each base-grid cell."""
    height, width = int(shape[0]), int(shape[1])
    origin_x, origin_y = float(origin[0]), float(origin[1])
    res = float(res)
    counts = np.zeros((height, width), dtype=np.uint16)
    for x, y, _z, s in rows:
        half = max(float(s) * 0.5, res * 0.5)
        ix0 = int(math.floor((float(x) - half - origin_x) / res))
        ix1 = int(math.ceil((float(x) + half - origin_x) / res))
        iy0 = int(math.floor((float(y) - half - origin_y) / res))
        iy1 = int(math.ceil((float(y) + half - origin_y) / res))
        if ix1 <= 0 or iy1 <= 0 or ix0 >= width or iy0 >= height:
            continue
        ix0 = max(0, ix0); iy0 = max(0, iy0)
        ix1 = min(width, max(ix0 + 1, ix1))
        iy1 = min(height, max(iy0 + 1, iy1))
        if ix0 < ix1 and iy0 < iy1:
            counts[iy0:iy1, ix0:ix1] += 1
    return counts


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


def _large_components(mask, min_cells):
    """Remove 8-connected components smaller than min_cells."""
    if min_cells <= 1:
        return mask.copy()
    h, w = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    kept = np.zeros_like(mask, dtype=bool)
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
        if len(comp) >= min_cells:
            for y, x in comp:
                kept[y, x] = True
    return kept


def filter_slab_mask(counts, min_cell_leaves=1, min_neighbors=0, min_component_cells=1):
    """Keep dense, locally supported, non-speckle obstacle cells.

    A cell enters the frame mask when it accumulates at least
    ``min_cell_leaves`` projected leaves, has at least ``min_neighbors``
    occupied 8-neighbours, and belongs to an 8-connected component of at least
    ``min_component_cells`` cells. Defaults are permissive; the replanner uses
    stricter values for noisy live OctoMap slabs.
    """
    min_cell_leaves = int(min_cell_leaves)
    min_neighbors = int(min_neighbors)
    min_component_cells = int(min_component_cells)
    if min_cell_leaves < 1:
        raise ValueError('min_cell_leaves must be >= 1')
    if min_neighbors < 0:
        raise ValueError('min_neighbors must be >= 0')
    if min_component_cells < 1:
        raise ValueError('min_component_cells must be >= 1')
    mask = np.asarray(counts) >= min_cell_leaves
    if min_neighbors > 0:
        mask &= _neighbor_count(mask) >= min_neighbors
    return _large_components(mask, min_component_cells)


def confirm_slab_mask(history, confirm_frames, require_current=True):
    """Temporal vote over recent frame masks, optionally gated by current frame."""
    if not history:
        return None
    votes = np.sum(history, axis=0)
    confirmed = votes >= int(confirm_frames)
    if require_current:
        confirmed &= history[-1]
    return confirmed
