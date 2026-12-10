from hashlib import sha256
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from build_hold_thrust_clock import LIBRARY, MARKER, patch_manager
from run_b0_hold_smoke import verified_thrust_clock


BLOCK = ('            stonefish_ros2::msg::ThrusterState msg;\n'
         '            msg.header.stamp = nh_->get_clock()->now();\n'
         '            msg.thrust[thID] = th->GetThrust();\n')


def test_only_clock_path_changes():
    out = patch_manager(BLOCK)
    assert 'Stage2TickNanoseconds(GetSimulationTime(true) - timeStep)' in out
    assert 'if(Stage2SampleClockEnabled())' in out
    assert 'else\n                msg.header.stamp = nh_->get_clock()->now();' in out
    assert out.endswith('            msg.thrust[thID] = th->GetThrust();\n')
    assert out.count(MARKER) == 1


@pytest.mark.parametrize('source', ['', BLOCK * 2, BLOCK + MARKER])
def test_changed_native_boundary_fails_closed(source):
    with pytest.raises(ValueError, match='publication site changed'):
        patch_manager(source)


def test_only_frozen_hash_match_is_accepted(tmp_path):
    baseline = tmp_path/'baseline'
    candidate = tmp_path/LIBRARY
    manifest = tmp_path/'build_provenance.json'
    baseline.write_bytes(b'baseline')
    candidate.write_bytes(b'candidate')
    manifest.write_text(json.dumps({'library': str(candidate), 'runtime_marker': MARKER,
                                    'library_sha256': sha256(b'candidate').hexdigest(),
                                    'baseline_library_sha256': sha256(b'baseline').hexdigest()}))
    assert verified_thrust_clock(manifest, baseline) == candidate
    candidate.write_bytes(b'mismatched')
    with pytest.raises(ValueError, match='provenance'):
        verified_thrust_clock(manifest, baseline)
