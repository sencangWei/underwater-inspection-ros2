import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import probe_hold_sdl_opengl as sdl


CONTEXT = dict(sdl_driver='offscreen', sdl_version='2.32.10', major=4, minor=6,
               core_profile=True, vendor='NVIDIA Corporation', renderer='NVIDIA GeForce RTX 4090 D',
               version='4.6.0 NVIDIA 580.76.05')


@pytest.mark.parametrize('override,passes', [
    ({}, True), ({'major': 4, 'minor': 2}, False), ({'core_profile': False}, False),
    ({'sdl_driver': ''}, False), ({'vendor': 'Intel'}, False), ({'renderer': 'llvmpipe'}, False),
])
def test_nvidia_preflight_checks_loaded_context(monkeypatch, override, passes):
    monkeypatch.setattr(sdl, 'query_context', lambda *_: {**CONTEXT, **override})
    assert sdl.probe(require_nvidia=True)['passed'] is passes


def test_context_creation_error_is_returned(monkeypatch):
    def unavailable(*_):
        raise RuntimeError('SDL disabled')

    monkeypatch.setattr(sdl, 'query_context', unavailable)
    result = sdl.probe()
    assert not result['passed']
    assert result['issues'] == ['SDL disabled']


def test_exclusive_result_file(monkeypatch, tmp_path):
    evidence = tmp_path/'probe.json'
    monkeypatch.setattr(sdl, 'query_context', lambda *_: CONTEXT)
    monkeypatch.setattr(sys, 'argv', ['probe', '--require-nvidia', '--out', str(evidence)])
    assert sdl.main() == 0
    original = evidence.read_text()
    assert json.loads(original)['opengl']['renderer'] == CONTEXT['renderer']
    with pytest.raises(SystemExit, match='2'):
        sdl.main()
    assert evidence.read_text() == original
