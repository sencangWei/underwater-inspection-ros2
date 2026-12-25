"""Make stage packages and experiment scripts importable from tests/stage3."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _d in ("stage3", "stage4", "stage2", "stage1", "experiments/audits", "experiments/probes",
           "tools/score", "tools/plot"):
    _p = str(ROOT / _d)
    if _p not in sys.path:
        sys.path.insert(0, _p)
