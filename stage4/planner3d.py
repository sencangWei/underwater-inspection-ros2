"""Legacy import path; implementation lives in ``b0.navigation.planner3d``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.navigation.planner3d import Planner3D  # noqa: E402

__all__ = ['Planner3D']
