from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import run_case


@pytest.mark.parametrize(("capture_only", "stock", "rate", "extra", "error"), [
    ("0", "0", "20", [], "--capture-present-hz requires STAGE1_CAPTURE_ONLY=1"),
    ("1", "1", "20", [], "--capture-present-hz requires STAGE1_CAPTURE_ONLY=1"),
    ("1", "0", "0", [], "--capture-present-hz requires STAGE1_CAPTURE_ONLY=1"),
    ("1", "0", "nan", [], "--capture-present-hz requires STAGE1_CAPTURE_ONLY=1"),
    ("1", "0", "20", ["--spectator-hz", "5"], "--spectator-hz cannot be used"),
])
def test_bad_capture_presentation_does_not_launch(monkeypatch, tmp_path, capsys,
                                                   capture_only, stock, rate, extra, error):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "180")
    monkeypatch.setenv("STAGE1_CAPTURE_ONLY", capture_only)
    monkeypatch.setenv("STONEFISH16_STOCK", stock)
    monkeypatch.setattr(run_case, "EVIDENCE", tmp_path)
    monkeypatch.setattr(sys, "argv", ["run_case.py", "T4", "1", "--capture-present-hz", rate, *extra])
    with pytest.raises(SystemExit) as exc:
        run_case.main()
    assert exc.value.code == 2
    assert error in capsys.readouterr().err
    assert not list(tmp_path.iterdir())
