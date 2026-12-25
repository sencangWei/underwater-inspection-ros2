from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'stage3'), str(ROOT/'stage4')]
from audit_native_3d_first_step import capsule_counts, clear
from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume


def volume():
    return Volume(np.full((41, 41, 41), FREE, dtype=np.int8), (-2.05,)*3, .1, 'local_ned')


def test_rear_unknown_inside_actual_start_is_not_ignored():
    grid = volume()
    grid.voxels[grid.index((-.5, 0, 0))] = UNKNOWN
    r = capsule_counts(grid, (0, 0, 0), (.15, 0, .04))
    assert r['unknown'] == 1 and not clear(r)


def test_rear_unknown_outside_sweep_can_be_left_unknown():
    grid = volume()
    idx = grid.index((-.7, 0, 0))
    grid.voxels[idx] = UNKNOWN
    assert clear(capsule_counts(grid, (0, 0, 0), (.15, 0, .04)))
    assert grid.voxels[idx] == UNKNOWN


def test_downward_step_and_lattice_border_are_checked_in_3d():
    grid = volume()
    grid.voxels[grid.index((.2, 0, .7))] = OCCUPIED
    assert clear(capsule_counts(grid, (0, 0, 0), (.18, 0, 0)))
    assert not clear(capsule_counts(grid, (0, 0, 0), (.18, 0, .12)))
    assert capsule_counts(grid, (1.35, 0, 0), (1.52, 0, 0))['border']
