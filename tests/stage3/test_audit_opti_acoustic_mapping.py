from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_opti_acoustic_mapping import acoustic_window, fuse, repeated_points


def test_acoustic_window_restricts_the_common_clock_without_changing_defaults():
    assert acoustic_window(10, 20) == (10, 20)
    assert acoustic_window(10, 20, 12, 18) == (12, 18)
    for begin, end in ((9, 18), (15, 21), (17, 16)):
        with pytest.raises(ValueError, match='common capture window'):
            acoustic_window(10, 20, begin, end)


def test_multiple_samples_at_one_tick_do_not_confirm_acoustic_voxel():
    xyz = np.asarray([[.01,0,0],[.02,0,0],[.08,0,0],[.09,0,0]])
    kept, ticks = repeated_points(xyz, np.asarray([1,1,1,2], dtype=np.int64))
    assert np.array_equal(kept, xyz[2:3])
    assert ticks.tolist() == [1]


def test_fusion_preserves_optical_points_colors_and_triangles():
    xyz = np.asarray([[0.,0,0],[.07,0,0],[0,.07,0]],dtype=np.float32)
    stereo = dict(xyz=xyz, rgb=np.zeros((3,3),dtype=np.uint8), faces=np.asarray([[0,1,2]]))
    sonar = dict(xyz=np.asarray([[.01,.01,.01],[.13,0,0]]), rgb=np.full((2,3),255,dtype=np.uint8))
    combined, count = fuse(stereo, sonar)
    assert count == 1
    assert combined['xyz'].dtype == stereo['xyz'].dtype
    assert combined['xyz'][:3].tobytes() == stereo['xyz'].tobytes()
    assert np.array_equal(combined['xyz'][3], sonar['xyz'][1].astype(np.float32))
    assert np.array_equal(combined['rgb'][:3], stereo['rgb'])
    assert np.array_equal(combined['faces'], stereo['faces'])
    assert combined['source_mask'].tolist() == [3,1,1,2]


def test_no_return_does_not_change_optical_map():
    stereo = dict(xyz=np.zeros((1,3)), rgb=np.ones((1,3),dtype=np.uint8), faces=np.empty((0,3),dtype=int))
    sonar = dict(xyz=np.empty((0,3)), rgb=np.empty((0,3),dtype=np.uint8))
    combined, count = fuse(stereo, sonar)
    assert count == 0
    assert np.array_equal(combined['xyz'], stereo['xyz'])
    assert combined['source_mask'].tolist() == [1]
