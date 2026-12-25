import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from filter_stereo_display_cloud import display_masks, run


def test_preserve_sparse_measured_surface_and_remap_only_its_faces(tmp_path):
    # Put the clutter first so a surviving triangle needs a real index remap.
    clutter = np.array([[2., 0., 0.], [2., .08, 0.], [2., 0., .08], [4., 4., 4.]])
    measured = np.array([[.08*x, .08*y, 0.] for y in range(3) for x in range(4)])
    fringe = np.array([[-.08, 0., 0.]])
    xyz = np.concatenate((clutter, measured, fringe))
    triangles = []
    for y in range(2):
        for x in range(3):
            k = 4*y + x
            triangles.extend(((k, k+1, k+4), (k+1, k+5, k+4)))
    triangles = np.asarray(triangles, dtype=np.int32)
    faces = np.concatenate(([[0, 1, 2]], triangles+len(clutter))).astype(np.int32)
    rgb = np.arange(3*len(xyz), dtype=np.uint8).reshape(-1, 3)
    support = np.arange(len(xyz)) + 2
    source = tmp_path/'observed.npz'
    np.savez_compressed(source, xyz=xyz, rgb=rgb, support=support, faces=faces,
                        anchor_tick_ns=np.int64(123), frame='stage3_odom')

    out = tmp_path/'filtered'
    run(source, out)
    with np.load(out/'radius_control.npz') as radius:
        assert radius['xyz'].shape == (0, 3)
        assert radius['faces'].shape == (0, 3)
    with np.load(out/'protected_surface.npz') as protected:
        assert np.array_equal(protected['xyz'], xyz[len(clutter):])
        assert np.array_equal(protected['rgb'], rgb[len(clutter):])
        assert np.array_equal(protected['support'], support[len(clutter):])
        assert np.array_equal(protected['faces'], triangles)
        assert protected['anchor_tick_ns'].item() == 123
        assert protected['frame'].item() == 'stage3_odom'
    report = json.loads((out/'summary.json').read_text())
    assert report['removed'] == len(clutter)
    assert report['extra_points_protected_by_faces'] == len(measured) + len(fringe)


def test_radius_density_excludes_the_point_itself():
    cells = np.indices((3, 3, 3)).reshape(3, -1).T
    xyz = .06*np.concatenate((cells, [[3, 1, 1], [1, 3, 1]]))
    faces = np.empty((0, 3), dtype=np.int32)
    dense, band = display_masks(xyz, faces)
    assert dense.all()
    assert not band.any()
    dense, _ = display_masks(xyz[:-1], faces)
    assert not dense.any()


@pytest.mark.parametrize('bad_faces', [[[-1, 0, 1]], [[0, 1, 3]], [[0., 1., 2.]]])
def test_reject_bad_face_indices(bad_faces):
    with pytest.raises(ValueError, match='in-range triangular face indices'):
        display_masks(np.zeros((3, 3)), np.array(bad_faces))


def test_reject_non_stereo_frame_without_producing_an_output(tmp_path):
    source = tmp_path/'other.npz'
    np.savez_compressed(source, xyz=np.zeros((3, 3)), rgb=np.zeros((3, 3), dtype=np.uint8),
                        support=np.ones(3), faces=np.array([[0, 1, 2]]),
                        anchor_tick_ns=123, frame='map')
    out = tmp_path/'filtered'
    with pytest.raises(ValueError, match='local stereo observation map'):
        run(source, out)
    assert not out.exists()
