import numpy as np
import pytest

from tools.build.merge_b0_south_sweep import merge, Volume


def test_merge_respects_bounds_and_occupied_cells():
    grid = np.full((12, 12, 12), -1, dtype=np.int8)
    grid[1, 1, 1] = 1
    grid[6, 6, 6] = 0
    base = Volume(grid, (0., 0., 0.), .06, 'local_ned')
    cells = np.zeros_like(grid)
    cells[5:10, 5:10, 5:10] = 1
    sweep = Volume(cells, (-.06, 0., 0.), .06, 'local_ned')
    result = merge(base, sweep)
    assert result.voxels[1, 1, 1] == 1
    assert result.voxels[6, 6, 6] == 1
    assert result.voxels[0, 1, 1] == 0
    assert result.voxels[-1, 1, 1] == -1
    assert np.array_equal(base.voxels, grid)
    with pytest.raises(ValueError, match='lattice'):
        merge(base, Volume(cells, (.03, 0., 0.), .06, 'local_ned'))
