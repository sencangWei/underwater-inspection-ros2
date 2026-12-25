from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from fls_free import BIN_M, MARGIN_M, MIN_RANGE_M, free_ranges


@pytest.fixture
def image():
    return np.zeros((256, 128), dtype=np.uint8)


def test_no_detection_or_weak_only_never_clears(image):
    assert not free_ranges(image).any()
    image[60, :] = 17
    assert not free_ranges(image).any()


def test_requires_both_adjacent_beams_without_wraparound(image):
    image[155, [0, 1, 127, 62, 63, 65, 66]] = 50
    assert not free_ranges(image).any()
    image[155, 64] = 18
    assert np.flatnonzero(free_ranges(image)).tolist() == [63, 64, 65]


def test_declining_profile_and_nearest_strong_instead_of_loudest(image):
    image[[158, 155, 152], [10, 11, 12]] = 18
    image[23, 10:13] = 255
    out = free_ranges(image)
    assert out.shape == (128,) and out.dtype.kind == 'f'
    assert out[11] == pytest.approx(MIN_RANGE_M + 100 * BIN_M - MARGIN_M)
    image[159, 10] = 18
    assert not free_ranges(image).any()


def test_closer_weak_bin_shortens_or_vetoes_without_moving_hits(image):
    image[44, 40:43] = 255
    image[155, 41] = 5
    original = image.copy()
    assert free_ranges(image)[41] == pytest.approx(MIN_RANGE_M + 100 * BIN_M - MARGIN_M)
    np.testing.assert_array_equal(image, original)
    image[255, 41] = 5
    assert not free_ranges(image).any()
    image[255, 40:43] = 18
    assert not free_ranges(image).any()


def test_invalid_image_fails_closed(image):
    for invalid in (image.astype(float), image.T, image[..., None]):
        with pytest.raises(ValueError):
            free_ranges(invalid)
