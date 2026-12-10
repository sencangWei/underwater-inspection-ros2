from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_b0_multiview_survey import (BAY_SECONDS, HERE, OFFSCREEN_MARKER, PHASE2, apply_demo_stereo,
                                     bay_live_query_jobs, bay_map_config, demo_command, has_runtime_marker,
                                     main, tracking_record_topics, verified_offscreen_core)
from pipe_functional_bay import (BAY_ENTRY_COVERAGE_KNOTS, BAY_ENTRY_COVERAGE_SECONDS,
                                 BAY_KNOTS, BAY_OBSERVED_START_KNOTS, BAY_OBSERVED_START_SECONDS)
import pipe_survey_reference as pipe_reference
from pipe_survey_reference import reference, within_corridor


def test_light_tracking_recording_only_removes_two_raw_image_payloads():
    retained=['/clock','/bluerov2/stereo/left/camera_info','/bluerov2/stereo/right/camera_info',
              '/bluerov2/imu','/bluerov2/pressure','/stage3/map/octomap_full','/stage2/feedback/odometry',
              '/bluerov2/odometry','/stage4/live_bay/guidance','/bluerov2/thruster_manager/input_stamped',
              '/bluerov2/setpoint/pwm','/bluerov2/thrusters_state','/inspection/contact/pipeline']
    topics=retained+['/bluerov2/stereo/left/image_color','/bluerov2/stereo/right/image_color']
    assert tracking_record_topics(topics,True)==retained
    assert tracking_record_topics(topics,False)==topics


@pytest.mark.parametrize('option', ['--pipe-bay-light-recording', '--pipe-track-light-recording'])
def test_light_recording_only_available_with_live_map(monkeypatch, capsys, option):
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', option])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert '--pipe-bay-light-recording requires --pipe-bay-live-map' in capsys.readouterr().err


def test_stationary_map_refresh_needs_new_observations_not_new_stamps():
    before=bay_map_config(False)['/**']['ros__parameters']
    after=bay_map_config(True)['/**']['ros__parameters']
    assert before['RGBD/LinearUpdate']=='0.05'
    assert after==dict(before,**{'RGBD/LinearUpdate':'0','RGBD/AngularUpdate':'0'})
    assert after['Rtabmap/DetectionRate']=='2' and after['Grid/RayTracing']=='true'


def test_latest_observation_keeps_graph_motion_gates_and_ray_tracing():
    baseline = bay_map_config(False)['/**']['ros__parameters']
    with_latest = bay_map_config(False,latest_observation=True)['/**']['ros__parameters']
    assert with_latest == {**baseline, 'map_always_update': True}


def test_latest_observation_rejects_incompatible_profiles(monkeypatch,capsys):
    monkeypatch.setattr(sys,'argv',['run','--pipe-bay-latest-observation'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'requires --pipe-bay-live-map' in capsys.readouterr().err
    monkeypatch.setattr(sys,'argv',['run','--pipe-bay-latest-observation','--pipe-bay-refresh-stationary-map'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'not allowed with argument' in capsys.readouterr().err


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


@pytest.mark.parametrize(('extra', 'expected'), [
    (['--pipe-bay-live-actual-start-max-age-ms', '1500'], 'requires --pipe-bay-live-query'),
    (['--pipe-bay-live-query', '--pipe-bay-live-actual-start-max-age-ms', '0'], 'must be positive'),
    (['--pipe-bay-live-query', '--pipe-bay-live-actual-start-max-age-ms', '-1'], 'must be positive'),
    (['--pipe-bay-observed-start'], 'requires the actual-start read-only probe'),
])
def test_actual_start_needs_fixed_probe_and_positive_map_age(monkeypatch, capsys, extra, expected):
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', '--cross-pipe',
                        '--pipe-functional-bay', '--pipe-bay-live-map', *extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert expected in capsys.readouterr().err


@pytest.mark.parametrize('observe_demo_tail', [False, True])
def test_actual_start_query_keeps_fixed_command_and_isolates_output(tmp_path, observe_demo_tail):
    common = [sys.executable, str(HERE/'probe_live_bay_3d.py'), '--pilot', str(tmp_path/'pilot.jsonl')]
    window = ['--task-seconds', str(BAY_SECONDS), *(['--observe-demo-tail'] if observe_demo_tail else [])]
    ros = ['--ros-args', '-p', 'use_sim_time:=true']
    fixed = [*common, '--output', str(tmp_path/'live_3d_queries.jsonl'), *window, *ros]
    assert bay_live_query_jobs(tmp_path, observe_demo_tail=observe_demo_tail) == {'pipe_3d_query': fixed}

    jobs = bay_live_query_jobs(tmp_path, actual_start_max_age_ms=1500, observe_demo_tail=observe_demo_tail)
    assert jobs == {'pipe_3d_query': fixed, 'pipe_3d_actual_start': [
        *common, '--output', str(tmp_path/'live_3d_actual_start.jsonl'), *window,
        '--start-from-admitted-pose', '--live-map-max-age-ms', '1500', *ros,
        '-r', '__node:=stage3_live_bay_3d_actual_start']}


def test_optional_approach_adds_only_in_corridor_stations_and_shares_window(tmp_path):
    np.testing.assert_array_equal(BAY_OBSERVED_START_KNOTS[:len(BAY_KNOTS)], BAY_KNOTS)
    anchor = np.array((-4., 1., 2.5, .27))
    for elapsed in np.linspace(BAY_SECONDS, BAY_OBSERVED_START_SECONDS, 81):
        assert within_corridor(anchor, reference(anchor, elapsed, BAY_OBSERVED_START_KNOTS), upstream=True)
    jobs = bay_live_query_jobs(tmp_path, actual_start_max_age_ms=1500, task_seconds=BAY_OBSERVED_START_SECONDS)
    assert all(argv[argv.index('--task-seconds')+1] == str(BAY_OBSERVED_START_SECONDS) for argv in jobs.values())


def test_entry_coverage_keeps_original_entrance_and_stays_upstream(tmp_path):
    knots = BAY_ENTRY_COVERAGE_KNOTS
    np.testing.assert_array_equal(knots[:len(BAY_KNOTS)], BAY_KNOTS)
    np.testing.assert_array_equal(knots[-1, 1:], BAY_OBSERVED_START_KNOTS[-1, 1:])
    assert np.all(np.diff(knots[:, 0])>0.) and np.max(knots[:, 1])<.93
    assert BAY_ENTRY_COVERAGE_SECONDS>BAY_OBSERVED_START_SECONDS
    anchor = np.array((-5., .05, 2.5, .27))
    assert all(within_corridor(anchor, reference(anchor, elapsed, knots), upstream=True)
               for elapsed in np.linspace(0., BAY_ENTRY_COVERAGE_SECONDS, 201))
    jobs = bay_live_query_jobs(tmp_path, actual_start_max_age_ms=1500, task_seconds=BAY_ENTRY_COVERAGE_SECONDS)
    assert all(argv[argv.index('--task-seconds')+1] == str(BAY_ENTRY_COVERAGE_SECONDS) for argv in jobs.values())


def test_entry_coverage_requires_downlooking_guarded_approach(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['run_b0_multiview_survey.py', '--cross-pipe',
                        '--pipe-functional-bay', '--pipe-bay-entry-coverage'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert 'requires --pipe-bay-floor-look and --pipe-bay-approach-brake' in capsys.readouterr().err


@pytest.mark.parametrize('coverage, knots', [('0', BAY_OBSERVED_START_KNOTS),
                                             ('1', BAY_ENTRY_COVERAGE_KNOTS)])
def test_entry_coverage_pilot_uses_same_guarded_corridor_and_handoff(monkeypatch, coverage, knots):
    monkeypatch.setenv('STAGE3_CROSS_PIPE_SURVEY', '1')
    monkeypatch.setenv('STAGE3_CROSS_PIPE_FUNCTIONAL_BAY', '1')
    monkeypatch.setenv('STAGE3_CROSS_PIPE_OBSERVED_START', '1')
    monkeypatch.setenv('STAGE3_CROSS_PIPE_APPROACH_BRAKE', '1')
    monkeypatch.setenv('STAGE3_CROSS_PIPE_ENTRY_COVERAGE', coverage)
    monkeypatch.setattr(pipe_reference.pilot, 'reference', pipe_reference.pilot.reference)
    monkeypatch.setattr(pipe_reference.pilot, 'within_corridor', pipe_reference.pilot.within_corridor)
    monkeypatch.setattr(pipe_reference.pilot, 'TASK_SECONDS', pipe_reference.pilot.TASK_SECONDS)
    monkeypatch.setattr(pipe_reference.pilot.qualified_pilot, 'CONTACTS',
                        pipe_reference.pilot.qualified_pilot.CONTACTS)
    anchor = np.array((-5., .05, 2.5, .27))

    def check_reference(*, setup_position):
        assert callable(setup_position)
        assert pipe_reference.pilot.TASK_SECONDS == knots[-1, 0]
        for t in (58., 72., knots[-1, 0]):
            current = pipe_reference.pilot.reference(anchor, t)
            np.testing.assert_array_equal(current, reference(anchor, t, knots))
            assert pipe_reference.pilot.within_corridor(anchor, current)
        return 0

    monkeypatch.setattr(pipe_reference.pilot, 'main', check_reference)
    assert pipe_reference.main() == 0


def test_affinity_covers_mapping_jobs_and_exact_pair_only_reaches_router():
    argv = ['/executable', 'option']
    assert demo_command('svin2', argv, {4,3}, {8,7}, True) == ['taskset','--cpu-list','3,4',*argv]
    assert demo_command('router', argv, {4,3}, {8,7}, True) == [
        'taskset','--cpu-list','7,8',*argv,'--dispatch-on-pair']
    for label in ('stonefish','bag','pilot','rtabmap','stage3_inputs','stage3_observer','pipe_3d_query',
                  'pipe_3d_actual_start'):
        assert demo_command(label, argv, {4,3}, {8,7}, True) == ['taskset','--cpu-list','7,8',*argv]
    assert demo_command('router', argv, None, None, False) == argv
    assert argv == ['/executable', 'option']
