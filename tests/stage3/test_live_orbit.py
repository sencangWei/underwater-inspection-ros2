import json
from hashlib import sha256
from pathlib import Path
import sys
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from native_fls.online import ORBIT_ENV, verified_orbit


def test_live_orbit_requires_verified_replay(tmp_path):
    replay=tmp_path/'fls152-validation/recheck'
    (replay/'on').mkdir(parents=True)
    exe=tmp_path/'okvis_node'
    exe.write_bytes(b'test fixture')
    digest=sha256(exe.read_bytes()).hexdigest()
    proof=dict(candidate=str(exe),candidate_sha256=digest)
    (tmp_path/'highlight.json').write_text(json.dumps(proof))
    parent=json.dumps(dict(candidate_sha256='parent'))
    command=dict(original_sha256='parent',candidate_sha256=digest,env=ORBIT_ENV)
    (replay/'on/command.json').write_text(json.dumps(command))
    (replay/'on/summary.json').write_text(json.dumps(dict(completed=True,process_exit={'native':0,'player':0})))
    (replay/'orbit.json').write_text(json.dumps(dict(acoustic={'verification':{'task_factors':10}})))
    binary, saved=verified_orbit(tmp_path,tmp_path,parent)
    assert binary==exe and json.loads(saved)['settings']['B0_FLS_FRONT']=='1'
    with pytest.raises(ValueError):
        verified_orbit(tmp_path,tmp_path,json.dumps({'candidate_sha256':'other'}))
    exe.write_bytes(b'changed')
    with pytest.raises(ValueError):
        verified_orbit(tmp_path,tmp_path,parent)
