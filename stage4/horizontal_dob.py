"""Legacy import path; implementation lives in ``b0.control.horizontal_dob``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.control.horizontal_dob import *  # noqa: E402,F401,F403
