from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_b0_multiview_survey import (OFFSCREEN_MARKER, PHASE2, apply_demo_stereo,
                                     demo_command, has_runtime_marker, main, verified_offscreen_core)


def test_stereo_snapshot_keeps_native_raster(tmp_path):
    condition = tmp_path / 'condition.yaml'
    condition.write_text('camera_profile: 480p\nother_setting: unchanged\n')
    robot = tmp_path / 'robot.scn'
    robot.write_text('<robot>'+''.join(
        f'<sensor name="camera_{side}"><specs resolution_x="640" resolution_y="480" '
        'horizontal_fov="75" /></sensor>' for side in ('left', 'right'))+'</robot>')
    application = tmp_path / 'svin2-application.yaml'
    original = (PHASE2 / 'sim-intended-imu-density.yaml').read_text()
    application.write_text(original)
    apply_demo_stereo(tmp_path, True)
    assert condition.read_text() == 'camera_profile: 720p\nother_setting: unchanged\n'
    assert all(spec.attrib == {'resolution_x': '1280', 'resolution_y': '720', 'horizontal_fov': '75'}
               for spec in ET.parse(robot).findall('.//specs'))
    actual = application.read_text()
    assert actual.count('image_dimension: [1280, 720]') == 2
    assert 'resizeFactor: 1.0' in actual
    assert [line for line in actual.splitlines() if 'T_SC:' in line] == [
        line for line in original.splitlines() if 'T_SC:' in line]
    assert (tmp_path / 'demo_svin2_profile.py').is_file()
    assert (tmp_path / 'demo_estimator_budget.json').is_file()


@pytest.mark.parametrize('extra', [
    ['--pipe-camera-height', '720'],
    ['--pipe-offscreen-core-build', 'nonexistent.json'],
    ['--pipe-demo-estimator-budget'],
    ['--cross-pipe', '--pipe-functional-bay', '--pipe-bay-live-map', '--pipe-demo-estimator-budget'],
])
def test_demo_options_require_functional_live_map_and_native_budget(monkeypatch, extra):
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', *extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2


def test_offscreen_core_requires_matching_marker_and_hashes(tmp_path):
    (tmp_path / 'frozen').mkdir()
    frozen = tmp_path / 'frozen/libStonefish.so'
    frozen.write_bytes(b'frozen')
    candidate = tmp_path / 'libStonefish.so'
    candidate.write_bytes(b'candidate')
    manifest = tmp_path / 'proof.json'
    proof = {'library': str(candidate), 'runtime_marker': OFFSCREEN_MARKER,
             'library_sha256': sha256(candidate.read_bytes()).hexdigest(),
             'baseline_sha256': sha256(frozen.read_bytes()).hexdigest()}
    manifest.write_text(json.dumps(proof))
    assert verified_offscreen_core(manifest, frozen) == candidate
    manifest.write_text(json.dumps({**proof, 'runtime_marker':'incorrect'}))
    with pytest.raises(ValueError, match='runtime marker'):
        verified_offscreen_core(manifest, frozen)


def test_marker_survives_shared_console_line():
    assert has_runtime_marker(
        f'stdin is not a terminal device. Keyboard handling disabled.{OFFSCREEN_MARKER}\n',
        OFFSCREEN_MARKER)
    assert not has_runtime_marker(f'{OFFSCREEN_MARKER}-not-confirmed\n', OFFSCREEN_MARKER)
    assert not has_runtime_marker('stdin is not a terminal device.\n', OFFSCREEN_MARKER)


@pytest.mark.parametrize('extra', [
    ['--pipe-native-cpus', '2'],
    ['--pipe-native-cpus', '2', '--pipe-aux-cpus', '2,3'],
    ['--pipe-native-cpus', '99', '--pipe-aux-cpus', '3'],
])
def test_demo_split_cpus_require_both_disjoint_allowed_masks(monkeypatch, extra):
    monkeypatch.setattr(os, 'sched_getaffinity', lambda pid: {2,3,4})
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', '--cross-pipe',
                        '--pipe-functional-bay', '--pipe-bay-live-map', '--pipe-camera-height', '720', *extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2


def test_immediate_router_dispatch_requires_opt_in_720p(monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', '--cross-pipe',
                        '--pipe-functional-bay', '--pipe-bay-live-map', '--pipe-dispatch-on-pair'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2


def test_affinity_covers_mapping_jobs_and_exact_pair_only_reaches_router():
    argv = ['/executable', 'option']
    assert demo_command('svin2', argv, {4,3}, {8,7}, True) == ['taskset','--cpu-list','3,4',*argv]
    assert demo_command('router', argv, {4,3}, {8,7}, True) == [
        'taskset','--cpu-list','7,8',*argv,'--dispatch-on-pair']
    for label in ('stonefish','bag','pilot','rtabmap','stage3_inputs','stage3_observer','pipe_3d_query'):
        assert demo_command(label, argv, {4,3}, {8,7}, True) == ['taskset','--cpu-list','7,8',*argv]
    assert demo_command('router', argv, None, None, False) == argv
    assert argv == ['/executable', 'option']
