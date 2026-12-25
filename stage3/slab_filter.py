"""Legacy import path; implementation lives in ``b0.navigation.slab_filter``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.navigation.slab_filter import (  # noqa: E402
    confirm_slab_mask,
    filter_slab_mask,
    project_leaf_counts,
    project_leaf_max_metric,
    radius_outlier_filter,
)

__all__ = ['confirm_slab_mask', 'filter_slab_mask', 'project_leaf_counts',
           'project_leaf_max_metric', 'radius_outlier_filter']
