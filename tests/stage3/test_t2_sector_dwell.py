import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import run_t2_sector_capture as capture


@pytest.mark.parametrize("treatment, expected_switch", [(False, 22.2), (True, 22.65)])
def test_capture_changes_only_opted_in_middle_switch(monkeypatch, tmp_path, treatment, expected_switch):
    out = tmp_path / "capture"
    argv = ["capture", str(out), "--staged"]
    if treatment:
        argv.append("--extend-first-staged-dwell")
    monkeypatch.setattr(sys, "argv", argv)
    monkeypatch.setattr(capture, "prepare", lambda *_: 40.)

    def acquire(_, duration, domain, sectors, schedule):
        assert duration == 40. and domain == 218
        assert sectors == {"reference": (-32, 16), "staged": (-32, 16)}
        assert schedule == ((15., -63, 1), (expected_switch, -84, -20), (29., -120, -56))
        return 0, []

    monkeypatch.setattr(capture, "acquire", acquire)
    capture.main()
    recorded = json.loads((out / "acquisition.json").read_text())
    assert ("fixture_dwell_experiment" in recorded) is treatment
    if treatment:
        assert recorded["fixture_dwell_experiment"]["tested_schedule"][1] == [22.65, -84, -20]


def test_capture_dwell_flag_refuses_wide_fixed_run(monkeypatch, tmp_path):
    out = tmp_path / "capture"
    monkeypatch.setattr(sys, "argv", ["capture", str(out), "--extend-first-staged-dwell"])
    with pytest.raises(SystemExit) as err:
        capture.main()
    assert err.value.code == 2
    assert not out.exists()
