from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_svin2_profile import apply_svin2_demo_budget
from run_b0_hold_smoke import PHASE2, scale_intrinsics


def test_limits_preserve_raw_raster_clock_and_four_sensor_flags(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(text)
    before = yaml.safe_load(text.removeprefix('%YAML:1.0\n'))
    apply_svin2_demo_budget(tmp_path)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    before['numKeyframes'] = 3
    before['ceres_options']['maxIterations'] = 4
    before['detection_options']['maxNoKeypoints'] = 160
    assert actual == before
    assert (tmp_path/'demo_estimator_budget.json').is_file()


def test_cannot_silently_apply_to_480p(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = (PHASE2/'sim-intended-imu-density.yaml').read_text()
    cfg.write_text(text)
    with pytest.raises(ValueError, match='1280x720'):
        apply_svin2_demo_budget(tmp_path)
    assert cfg.read_text() == text


def test_two_iterations_explicitly_freeze_minimum_and_maximum(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    cfg.write_text(scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720))
    apply_svin2_demo_budget(tmp_path, iteration_limit=2)
    text = cfg.read_text()
    assert 'minIterations: 2' in text and 'maxIterations: 2' in text
    assert 'timeLimit: 0.035' in text
