"""Add the opt-in loop guard to an isolated copy of the pinned M10 build."""
from pathlib import Path

p = Path("prepare.py")
s = p.read_text()
key = "                    cv::Mat trialCovariance;"
assert s.count(key) == 1 and "b0WeightLoops" not in s
s = s.replace(key, "                    b0WeightLoops(links, [&](int a,int b){return b0Distant(_memory->getSignature(a), _memory->getSignature(b));});\n" + key)
s = s.replace('#include "continuity.h"', '#include "continuity.h"\\n#include "consistent.h"')
p.write_text(s)
