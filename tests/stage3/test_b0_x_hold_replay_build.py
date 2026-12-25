from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'stage3'))
from run_b0_live_opti_acoustic import X_HOLD_REPLAY_SETTINGS, x_hold_replay_candidate


def test_x_hold_replay_settings_match_validated_off_pair():
    evidence = ROOT/'evidence/phase3/b0-x-hold-20261211/replay'
    assert json.loads((evidence/'off-gate.json').read_text())['passed']
    assert X_HOLD_REPLAY_SETTINGS == json.loads((evidence/'replay.json').read_text())['settings']


def test_x_hold_replay_requires_full_qr_ancestry_and_candidate_hash(tmp_path):
    parent = tmp_path/'parent'
    candidate = tmp_path/'candidate'
    parent.write_bytes(b'full qr parent')
    candidate.write_bytes(b'variant')
    payload = dict(passed=True, candidate=str(candidate),
                   only_replaced_archive_members=['Frontend.cpp.o'],
                   full_qr_parent_sha256=sha256(parent.read_bytes()).hexdigest(),
                   candidate_sha256=sha256(candidate.read_bytes()).hexdigest(),
                   one_matcher_parent_sha256='1'*64,
                   environment={'STAGE2_B0_ABSOLUTE_FINGERPRINT': '1'})
    manifest = tmp_path/'build.json'
    manifest.write_text(json.dumps(payload))
    assert x_hold_replay_candidate(manifest, parent) == candidate
    candidate.write_bytes(b'other executable')
    with pytest.raises(ValueError, match='provenance'):
        x_hold_replay_candidate(manifest, parent)
    candidate.write_bytes(b'variant')
    parent.write_bytes(b'other base executable')
    with pytest.raises(ValueError, match='provenance'):
        x_hold_replay_candidate(manifest, parent)
