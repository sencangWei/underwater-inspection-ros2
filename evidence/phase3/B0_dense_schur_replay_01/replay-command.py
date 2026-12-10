
from pathlib import Path
import json
import sys
import run_b0_native_timing_replay as r
proof, source, out, arm, domain=sys.argv[1:]
j=json.loads(Path(proof).read_text())
r.ENV.update(j['environment'])
r.ENV.update(j['solver_arm_environment'][arm])
path=Path(out)
if not r.replay(Path(source), path, Path(j['candidate']), j['candidate_sha256'], int(domain), ('STAGE2_VIO_STATE_TRACE',), record_state=True):
    path.rename(path.with_name(path.name+'_failed'))
    raise SystemExit(1)
