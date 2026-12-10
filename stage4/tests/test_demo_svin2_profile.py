import json
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_svin2_profile import apply_svin2_demo_budget, pending_pose_notice
from run_b0_hold_smoke import PHASE2, limit_physics_workers, scale_intrinsics
from xml.etree import ElementTree as ET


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


def test_explicit_half_estimator_is_labelled_as_not_native_720p(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    text = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(scale_intrinsics(text,360,estimator_resize=True,raw_height=720))
    with pytest.raises(ValueError,match='configured'):
        apply_svin2_demo_budget(tmp_path)
    apply_svin2_demo_budget(tmp_path,half_estimator=True)
    profile = json.loads((tmp_path/'demo_estimator_budget.json').read_text())
    assert profile['raster'] == [640,360] and profile['raw_raster'] == [1280,720]
    assert profile['resize_factor'] == .5


def test_two_keyframes_only_changes_the_demo_keyframe_budget(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    original = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path, keyframe_limit=2)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    expected = yaml.safe_load(original.removeprefix('%YAML:1.0\n'))
    expected['numKeyframes'] = 2
    expected['ceres_options']['maxIterations'] = 4
    expected['detection_options']['maxNoKeypoints'] = 160
    assert actual == expected


def test_keypoint_probe_changes_only_the_per_eye_cap_relative_to_demo(tmp_path):
    cfg = tmp_path / 'svin2-application.yaml'
    original = scale_intrinsics((PHASE2/'sim-intended-imu-density.yaml').read_text(),720)
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path)
    baseline = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    (tmp_path/'demo_estimator_budget.json').unlink()
    cfg.write_text(original)
    apply_svin2_demo_budget(tmp_path, keypoint_limit=120)
    actual = yaml.safe_load(cfg.read_text().removeprefix('%YAML:1.0\n'))
    baseline['detection_options']['maxNoKeypoints'] = 120
    assert actual == baseline
    assert actual['camera_params']['camera_rate'] == 10


def test_neutral_join_is_new_inside_age_same_epoch_and_exact_status_only():
    status = dict(source_ns=90, clock_map_id='same', feedback_source='svin2', truth_comparison=False,
                  horizontal_valid=True, time_status='valid', reason='selected_source_admitted')
    assert pending_pose_notice(status, 100, 'same', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'same', 85, True, 15)
    assert not pending_pose_notice(status, 106, 'same', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'different', 85, False, 15)
    assert not pending_pose_notice(status, 100, 'same', 90, False, 15)
    assert not pending_pose_notice(dict(status, horizontal_valid=False), 100, 'same', 85, False, 15)


@pytest.mark.parametrize('solver', ['', '<solver><erp value=".2"/></solver>'])
def test_physics_workers_are_an_isolated_stonefish_solver_option(tmp_path, solver):
    world = tmp_path/'world.scn'
    world.write_text(f'<scenario>{solver}<environment><ocean waves="unchanged"/>'
                     '</environment></scenario>')
    limit_physics_workers(world, 4)
    root = ET.parse(world).getroot()
    assert root.find('solver/multithreading').attrib == {'max_physics_threads': '4'}
    assert root.find('environment/ocean').attrib == {'waves': 'unchanged'}
    if solver:
        assert root.find('solver/erp').attrib == {'value': '.2'}
