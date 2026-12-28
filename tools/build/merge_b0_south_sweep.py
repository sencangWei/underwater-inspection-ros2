"""Merge the B0 south sweep into survey_05 on their shared local NED lattice."""
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_closing
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src'))
from b0.mapping.volume import FREE, OCCUPIED, UNKNOWN, Volume


def merge(base, sweep):
    offset = (sweep.origin - base.origin) / base.step
    if not np.isclose(base.step, sweep.step) or not np.allclose(offset, np.rint(offset), atol=1e-4):
        raise ValueError('surveys must share a voxel lattice')

    # Same radius outlier filter as survey_05, then close single-cell gaps.
    obs = sweep.voxels.copy()
    hits = np.argwhere(obs == OCCUPIED)
    points = hits * sweep.step
    counts = cKDTree(points).query_ball_point(points, .25, return_length=True)
    obs[tuple(hits[counts < 60].T)] = UNKNOWN
    obs[(obs == UNKNOWN) & binary_closing(obs == FREE, iterations=1)] = FREE

    # Keep the original bounds. Occupied wins conflicts in either direction.
    src = np.argwhere(obs != UNKNOWN)
    dst = src + np.rint(offset).astype(int)
    grid = base.voxels.copy()
    inside = np.all((dst >= 0) & (dst < grid.shape), axis=1)
    cells = tuple(dst[inside].T)
    grid[cells] = np.maximum(grid[cells], obs[tuple(src[inside].T)])
    return Volume(grid, base.origin, base.step, 'local_ned')


if __name__ == '__main__':
    phase = ROOT / 'evidence/phase3'
    prefix = 'B0_live_opti_echo_omniscan3d_'
    base = Volume.read(phase / (prefix + 'blind_survey_05_measured_volume_01/planning_volume_measured.npz'))
    sweep = Volume.read(phase / (prefix + 'south_sweep_01_fls/planning_volume.npz'))
    out = phase / (prefix + 'south_sweep_01_merged/planning_volume_measured.npz')
    out.parent.mkdir(exist_ok=True)
    merge(base, sweep).write(out, 'survey_05 measured + south_sweep_01 native FLS 4m ROR 0.25/60 close 1, occupied priority')
    print(out)
