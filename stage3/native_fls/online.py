"""Select only the isolated native binary verified in the B0 orbit replay."""
from hashlib import sha256
import json
from pathlib import Path

ORBIT_ENV = dict(B0_FLS_FRONT='1', B0_FLS_ORBIT='1', B0_FLS_PLANE='0',
                 B0_FLS_ADAPTIVE='1', B0_FLS_FIXED_UM='12000')


def verified_orbit(build, trials, parent_manifest):
    parent = json.loads(parent_manifest)
    replay = trials/'fls152-validation/recheck'
    command = json.loads((replay/'on/command.json').read_text())
    summary = json.loads((replay/'on/summary.json').read_text())
    score = json.loads((replay/'orbit.json').read_text())
    proof = json.loads((build/'highlight.json').read_text())
    binary = (build/'okvis_node').resolve(strict=True)
    digest = sha256(binary.read_bytes()).hexdigest()
    if not (Path(proof['candidate']).resolve() == binary
            and digest == proof['candidate_sha256'] == command['candidate_sha256']
            and parent['candidate_sha256'] == command['original_sha256']
            and summary['completed'] and not any(summary['process_exit'].values())
            and score['acoustic']['verification']['task_factors'] > 0
            and all(command['env'].get(k) == v for k,v in ORBIT_ENV.items())):
        raise ValueError('unverified B0 live orbit binary, parent or factor settings')
    proof.update(parent_sha256=parent['candidate_sha256'], settings=ORBIT_ENV,
                 replay=str(replay), mode='B0 live orbit')
    return binary, json.dumps(proof,indent=2).encode()
