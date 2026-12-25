"""Legacy import path; implementation lives in ``b0.mapping.fls_free``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.mapping.fls_free import (  # noqa: E402
    BEAMS,
    BIN_M,
    BINS,
    MARGIN_M,
    MAX_RANGE_M,
    MIN_RANGE_M,
    NEIGHBOR_BINS,
    STRONG,
    SUSPECT,
    free_ranges,
    projected_free_ends,
)

__all__ = ['BEAMS', 'BIN_M', 'BINS', 'MARGIN_M', 'MAX_RANGE_M', 'MIN_RANGE_M',
           'NEIGHBOR_BINS', 'STRONG', 'SUSPECT', 'free_ranges', 'projected_free_ends']
