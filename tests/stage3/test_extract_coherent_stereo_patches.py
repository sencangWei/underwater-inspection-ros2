import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from extract_coherent_stereo_patches import coherent_patch_cloud


def test_shared_vertex_does_not_extend_a_measured_patch():
    points = [[x*.06, y*.06, 0.] for y in range(3) for x in range(4)]
    points.extend(([0., 0., .2], [0., -.2, .2], [0., -.25, .22]))
    triangles = []
    for y in range(2):
        for x in range(3):
            i = y*4+x
            triangles.extend(((i, i+1, i+4), (i+1, i+4, i+5)))
    geometry = dict(xyz=np.array(points), rgb=np.zeros((15, 3), np.uint8), support=np.full(15,2),
                    faces=np.array(triangles+[(0,12,13), (12,13,14)]), anchor_tick_ns=np.int64(1),
                    frame='stage3_odom')
    result, patches = coherent_patch_cloud(geometry)
    assert len(patches) == 1
    assert np.array_equal(result['xyz'], geometry['xyz'][:12])
    assert np.array_equal(result['faces'], triangles)


def test_no_triangles_does_not_fill_surface():
    scene = dict(xyz=np.zeros((1,3)), rgb=np.zeros((1,3),np.uint8), support=np.array([5]),
                 faces=np.empty((0,3),dtype=int), anchor_tick_ns=np.int64(1), frame='stage3_odom')
    result, patches = coherent_patch_cloud(scene)
    assert result['xyz'].shape == result['faces'].shape == (0,3)
    assert patches == []
