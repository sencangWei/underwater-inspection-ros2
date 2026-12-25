"""Regression checks for opt-in B0 rendering timing probes."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import run_b0_multiview_survey as survey


@pytest.mark.parametrize('args, reason', [
    (['--pipe-optical-spectrum'], 'requires --pipe-stereo-first-build'),
    (['--pipe-stereo-first-build', 'missing.json'], 'requires the B0 stereo poll bridge'),
])
def test_timing_requires_isolated_simulator(args, reason, monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['survey', *args])
    with pytest.raises(SystemExit) as error:
        survey.main()
    assert error.value.code == 2
    assert reason in capsys.readouterr().err
