from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from t2_acoustic_subsweep import contiguous_capture_pair


def beam_rows(bins, at=0):
    return [dict(stamp_ns=at+i, bearing_bin=b) for i,b in enumerate(bins)]


def test_measured_reverse_fragment_preserves_exact_rows_and_subset():
    previous = beam_rows(range(7), at=100)
    moving = beam_rows(range(6,1,-1), at=106)
    bounds, (first, second) = contiguous_capture_pair(previous, moving, 100, 5)
    assert bounds == (2,6)
    assert first == previous[2:]
    assert second == moving


def test_prior_support_and_frozen_width_cannot_be_reused():
    previous = beam_rows(range(7), at=100)
    moving = beam_rows(range(6,-1,-1), at=106)
    assert contiguous_capture_pair(previous, moving, 102, 5) is None
    assert contiguous_capture_pair(previous, moving, 103, 3) is not None


def test_missing_ray_cannot_be_recreated_or_reordered():
    previous = beam_rows([0,1,2,3,4,5], at=100)
    assert contiguous_capture_pair(previous, beam_rows([5,4,2,1], at=105), 0, 4) is None
    assert contiguous_capture_pair(previous, beam_rows([4,5,3,2], at=105), 0, 4) is None
    assert contiguous_capture_pair(previous, beam_rows([5,4,3,2], at=104), 0, 4) is None
