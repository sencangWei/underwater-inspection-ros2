"""Legacy import path; implementation lives in ``b0.mapping.volume``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.mapping.volume import (  # noqa: E402
    CertifiedSpace,
    EndpointSpace,
    FixedDepthSpace,
    FREE,
    OCCUPIED,
    UNKNOWN,
    Volume,
)

__all__ = ['CertifiedSpace', 'EndpointSpace', 'FixedDepthSpace', 'FREE', 'OCCUPIED',
           'UNKNOWN', 'Volume']
