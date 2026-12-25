from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from compare_survey_coverage import BOX_NORMALS, compare_masks, compare_target, equal_reference, supported_mask
from score_surface_reconstruction import score


@pytest.fixture
def box():
    return (np.array([0., 0., 3.]), np.ones(3),
            np.array([[0, -1, 2.2], [0, -1, 2.4], [0, 1, 3.8], [0, 1, 3.6]]),
            np.array([BOX_NORMALS['west']]*2 + [BOX_NORMALS['east']]*2), False)


def test_mask_sets_preserve_ids_and_envelope(box):
    old = np.array([True, True, False, False])
    new = np.array([False, True, True, False])
    result = compare_masks(old, new, box[2], np.ones(4, dtype=bool))
    assert result['shared']['patch_ids'] == [1]
    assert result['new_only']['patch_ids'] == [2]
    assert result['old_only']['patch_ids'] == [0]
    assert result['union']['patch_ids'] == [0, 1, 2]
    assert result['union']['depth_ned'] == dict(min_m=2.2, max_m=3.8, span_m=1.6, distinct_rows=3)


def test_surface_support_respects_visible_face_and_existing_gate(box):
    visible = np.array([True, True, True, False])
    points = np.array([[0, -.99, 2.4], [0, -.73, 2.2], [0, 1, 3.8], [0, 1, 3.6], [0, 1, 1.5]])
    mask = supported_mask(points, box, visible)
    assert np.flatnonzero(mask).tolist() == [1, 2]
    assert mask.sum() == score(points, box, visible)['supported_visible_patches']
    assert not supported_mask(np.empty((0, 3)), box, visible).any()
    east = np.all(box[3] == BOX_NORMALS['east'], axis=1)
    absent = np.zeros(4, dtype=bool)
    face = compare_target(box, (absent, absent), (visible, mask), east)
    assert face['reference_patches'] == 2
    assert face['supported']['new_only']['patch_ids'] == [2]
    assert face['supported']['old']['depth_ned']['span_m'] is None


def test_cylinder_support_respects_depth_trim_and_existing_gate():
    patches = np.array([[1, 0, 1.2], [0, 1, 2.], [-1, 0, 3.9]])
    target = (np.array([0., 0., 3.]), (1., 1., 4.), patches, np.zeros_like(patches), True)
    points = np.array([[.98, 0, 1.2], [0, .81, 2.], [-1, 0, 4.02]])
    visible = np.ones(3, dtype=bool)
    mask = supported_mask(points, target, visible)
    assert np.flatnonzero(mask).tolist() == [0]
    assert mask.sum() == score(points, target, visible)['supported_visible_patches']


def test_cannot_compare_changed_reference_patches(box):
    assert equal_reference({'storage_crate': box}, {'storage_crate': box})
    moved = (box[0], box[1], box[2]+.01, box[3], box[4])
    assert not equal_reference({'storage_crate': box}, {'storage_crate': moved})
