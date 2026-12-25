"""Legacy import path; implementation lives in ``b0.adapters.ros2.nav2_replanner_node``."""
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
_SRC = _ROOT / 'src'
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from b0.adapters.ros2.nav2_replanner_node import (  # noqa: E402
    LiveNav2Replanner,
    certify_depth_profile,
    main,
    safe_mask,
)

__all__ = ['LiveNav2Replanner', 'certify_depth_profile', 'main', 'safe_mask']

if __name__ == '__main__':
    main()
