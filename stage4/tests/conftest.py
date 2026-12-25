"""Make stage4 modules and moved experiments/audits importable for stage4 tests."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
for _d in ("stage4", "experiments/audits", "experiments/probes"):
    _p = str(ROOT / _d)
    if _p not in sys.path:
        sys.path.insert(0, _p)
