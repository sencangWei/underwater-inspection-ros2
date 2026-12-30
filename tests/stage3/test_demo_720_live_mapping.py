from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_b0_multiview_survey import (BAY_SECONDS, HERE, OFFSCREEN_MARKER, PHASE2, apply_demo_stereo,
                                     apply_stereo_contrast,
                                     bay_live_query_jobs, bay_map_config, demo_command, has_runtime_marker,
                                     main, tracking_record_topics, verified_offscreen_core)
from pipe_functional_bay import (BAY_ENTRY_COVERAGE_KNOTS, BAY_ENTRY_COVERAGE_SECONDS,
                                 BAY_KNOTS, BAY_OBSERVED_START_KNOTS, BAY_OBSERVED_START_SECONDS)
import pipe_survey_reference as pipe_reference
from pipe_survey_reference import reference, within_corridor


def test_native_contrast_uses_reader_keys_and_rejects_duplicate_configuration(tmp_path):
    application = tmp_path / 'svin2-application.yaml'
    original = '%YAML:1.0\ndetection_options:\n  maxNoKeypoints: 400\nisCLAHE: false\nresizeFactor: 0.75\n'
    application.write_text(original)
    apply_stereo_contrast(application)
    updated = application.read_text()
    assert updated == ('%YAML:1.0\ndetection_options:\n  maxNoKeypoints: 160\n'
                       'histogramMethod: CLAHE\nclaheClipLimit: 2.0\nresizeFactor: 0.75\n')
    with pytest.raises(ValueError):
        apply_stereo_contrast(application)
    assert application.read_text() == updated


def test_native_contrast_requires_live_360p_tracking(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['run', '--pipe-stereo-contrast'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert '--pipe-stereo-contrast requires' in capsys.readouterr().err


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


def test_original_rate_tracking_uses_only_admitted_start_planner(tmp_path):
    jobs = bay_live_query_jobs(tmp_path, actual_start_max_age_ms=1500,
                               task_seconds=BAY_OBSERVED_START_SECONDS, tracking=True,
                               replan_on_native_map=True, actual_start_only=True)
    assert set(jobs) == {'pipe_3d_actual_start'}
    argv = jobs['pipe_3d_actual_start']
    assert '--tracking-guidance' in argv and '--replan-on-native-map' in argv
    assert '--observe-demo-tail' not in argv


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


def test_bay_anchor_keeps_other_mapping_options_unchanged():
    baseline = bay_map_config(False, latest_observation=True)['/**']['ros__parameters']
    candidate = bay_map_config(False, latest_observation=True, anchor_latest=True)['/**']['ros__parameters']
    assert 'RGBD/OptimizeFromGraphEnd' not in baseline
    assert candidate == {**baseline, 'RGBD/OptimizeFromGraphEnd': 'true'}


def test_pillar_inputs_isolate_estimator_without_mutating_live_command():
    from run_b0_multiview_survey import pillar_estimator_command
    cmd=['svin2','-p','depth_pressure_topic:=/stage2/feedback/svin2_pressure']
    assert pillar_estimator_command(cmd,'fusion') == cmd
    assert pillar_estimator_command(cmd,'vio-pressure') == cmd+['-p','sonar_beam_topic:=/stage2_vio/private_unused_range']
    assert 'depth_pressure_topic:=/stage2_vio/private_unused_pressure' in pillar_estimator_command(cmd,'vio')
    with pytest.raises(ValueError):
        pillar_estimator_command([], 'vio')


def test_half_rate_requires_pace_capable_poll_proof(tmp_path):
    from run_b0_multiview_survey import verified_stereo_poll_bridge
    binary = tmp_path / 'stonefish_simulator'
    binary.write_bytes(b'probe')
    digest = sha256(binary.read_bytes()).hexdigest()
    data = dict(binary=str(binary), baseline_sha256=digest, binary_sha256=digest,
                runtime_env='STAGE4_STEREO_POLL_HZ')
    proof = tmp_path / 'proof.json'
    proof.write_text(json.dumps(data))
    assert verified_stereo_poll_bridge(proof, binary) == binary
    with pytest.raises(ValueError, match='provenance'):
        verified_stereo_poll_bridge(proof, binary, half_rate=True)
    proof.write_text(json.dumps(dict(data, pace_env='STAGE4_SIM_WALL_PACE')))
    assert verified_stereo_poll_bridge(proof, binary, half_rate=True) == binary


def test_raw_pillar_images_only_for_rings(monkeypatch, capsys):
    monkeypatch.setattr(sys,'argv',['run','--pillar-record-stereo'])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert '--pillar-record-stereo requires' in capsys.readouterr().err


def test_pillar_sensor_bag_excludes_truth_and_commands(tmp_path):
    from run_b0_multiview_survey import pillar_sensor_command
    from run_b0_native_timing_replay import TOPICS
    cmd = pillar_sensor_command(tmp_path/'record')
    assert tuple(v for v in cmd if v.startswith('/') and v != str(tmp_path/'record')) == TOPICS
    assert cmd[cmd.index('--compression-mode')+1] == 'message'
    assert cmd[cmd.index('--compression-format')+1] == 'zstd'


@pytest.mark.parametrize('flags,reason', [
    ([], 'requires pillar rings'),
    (['--rear-pillar','--pillar-rings','--pillar-record-stereo'], 'requires pillar rings'),
    (['--rear-pillar','--pillar-rings'], 'requires a fresh path'),
])
def test_sensor_bag_rejects_ambiguous_recording(monkeypatch, tmp_path, capsys, flags, reason):
    monkeypatch.setattr(sys, 'argv', ['run', *flags, '--pillar-sensor-bag', str(tmp_path)])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert '--pillar-sensor-bag ' + reason in capsys.readouterr().err


@pytest.mark.parametrize('extra,reason', [
    ([], 'requires an isolated B0 full QR build'),
    (['--pipe-full-qr-build','unused'], 'requires isolated B0 half-rate fusion rings'),
    (['--pipe-full-qr-build','unused','--pillar-iteration-probe'], 'requires an isolated B0 full QR build'),
])
@pytest.mark.parametrize('flag',['--pillar-image-steps','--pillar-gravity-steps'])
def test_pillar_orientation_probe_is_isolated(monkeypatch, capsys, extra, reason, flag):
    monkeypatch.setattr(sys, 'argv', ['run',flag,'4',*extra])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert reason in capsys.readouterr().err


@pytest.mark.parametrize('enhanced', [True, False])
def test_industrial_navigation_uses_720p_and_200hz(tmp_path, enhanced):
    import industrial_imu
    import run_b0_live_opti_acoustic as live
    (tmp_path/'condition.yaml').write_text('camera_profile: 480p\n')
    (tmp_path/'sensor-profile.json').write_text('{}')
    robot = tmp_path/'robot.scn'
    robot.write_text('<robot><sensor type="imu" rate="50"><noise/></sensor>'+''.join(
        f'<sensor name="camera_{side}"><specs resolution_x="640" resolution_y="480" '
        'horizontal_fov="75" /></sensor>' for side in ('left', 'right'))+'</robot>')
    app = tmp_path/'svin2-application.yaml'
    app.write_text((PHASE2/'sim-intended-imu-density.yaml').read_text())
    live.configure_live_sensors(tmp_path, enhanced=enhanced)
    assert ('histogramMethod: CLAHE' in app.read_text()) == enhanced
    assert ('isCLAHE: false' in app.read_text()) != enhanced
    manifest = json.loads((tmp_path/'sensor-profile.json').read_text())
    assert manifest['imu_hz'] == manifest['physics_hz'] == 200
    imu = ET.parse(robot).find('.//sensor[@type="imu"]')
    assert float(imu.get('rate')) == 200
    for field, key in [('angular_velocity','sigma_g_c'), ('linear_acceleration','sigma_a_c')]:
        sample = np.fromstring(imu.find('noise').get(field), sep=' ')
        assert sample.shape == (3,)
        assert np.allclose(sample, industrial_imu.PROFILE[key]*np.sqrt(200))
    data = app.read_text()
    assert 'imu_rate: 200\n' in data
    assert data.count('image_dimension: [1280, 720]') == 2
    assert 'resizeFactor: 1.0' in data
    assert not (tmp_path/'demo_estimator_budget.json').exists()


def test_image_release_rejects_wrong_binary(tmp_path, monkeypatch):
    import run_b0_live_opti_acoustic as live
    monkeypatch.setattr(live, 'ROOT', tmp_path)
    assert live.image_release_helper(tmp_path/'legacy'/'okvis_node') is None
    native = tmp_path/'.local/releases/svin2-img1230/okvis_node'
    native.parent.mkdir(parents=True)
    native.write_bytes(b'unrelated')
    with pytest.raises(ValueError, match='mismatched SVIn2'):
        live.image_release_helper(native)
