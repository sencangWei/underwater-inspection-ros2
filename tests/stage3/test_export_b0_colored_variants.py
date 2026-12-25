from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/export"))
from export_b0_colored_variants import read_cloud, sor_mask, write_cloud


def test_original_rgb_round_trips_and_camera_tail_is_ignored(tmp_path):
    native = tmp_path/'native.ply'
    native.write_text('ply\nformat ascii 1.0\nelement vertex 1\n'
                      'property float z\nproperty float y\nproperty float x\n'
                      'property float nx\nproperty uchar blue\nproperty uchar green\nproperty uchar red\n'
                      'element camera 1\nproperty float camera_x\nend_header\n'
                      '3 2 1 0 .0 88 255\n0\n')
    cloud = read_cloud(native)
    np.testing.assert_array_equal(cloud, [[1, 2, 3, 255, 88, 0]])
    exported = tmp_path/'exported.ply'
    write_cloud(exported, cloud)
    np.testing.assert_array_equal(read_cloud(exported), cloud)


def test_fixed_sor_removes_distant_point_but_keeps_sampled_plane():
    x, y = np.meshgrid(np.linspace(0, .15, 6), np.linspace(0, .15, 6))
    xyz = np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size)))
    mask, stats = sor_mask(np.vstack((xyz, [2, 2, 2])))
    np.testing.assert_array_equal(mask, [True]*len(xyz)+[False])
    assert stats['neighbors'] == 24
    assert stats['threshold_m'] == stats['mean_neighbor_distance_m'] + stats['sample_stddev_m']
