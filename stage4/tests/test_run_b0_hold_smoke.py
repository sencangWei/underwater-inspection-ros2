from pathlib import Path
from hashlib import sha256
import json
import sys
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run_b0_hold_smoke import (RAW_STEREO_TOPICS, ROOT, apply_stereo_raster, main, placement,
                               prepare_current_step, scale_intrinsics, snapshot_extra, verified_prediction_shadow,
                               write_disturbance_score, write_pre_release_flow_score)
from station_hold import reset_velocity_integrators


CAM = '''    image_dimension: [640, 480]
    distortion_coefficients: [0.0, 0.0, 0.0, 0.0]
    focal_length: [400.0, 400.0]
    principal_point: [320.0, 240.0]
'''
MODEL = '''<robot>
<sensor name="camera_left" rate="10"><specs resolution_x="640" resolution_y="480" horizontal_fov="75"/><origin xyz="0 -.06 0"/></sensor>
<sensor name="camera_right" rate="10"><specs resolution_x="640" resolution_y="480" horizontal_fov="75"/><origin xyz="0 .06 0"/></sensor>
</robot>'''


def test_prediction_shadow_keeps_ordinary_feedback_and_limits_only_recording(tmp_path):
    parent=tmp_path/'verified'; parent.write_bytes(b'parent')
    candidate=tmp_path/'shadow'; candidate.write_bytes(b'shadow')
    manifest=tmp_path/'manifest.json'
    proof=dict(passed=True,candidate=str(candidate),parent_sha256=sha256(b'parent').hexdigest(),
               candidate_sha256=sha256(b'shadow').hexdigest(),environment={'STAGE2_IMU_PREDICTION_SHADOW':'1'},
               only_replaced_node_object='CMakeFiles/okvis_node.dir/src/okvis_node.cpp.o')
    manifest.write_text(json.dumps(proof))
    assert verified_prediction_shadow(manifest,parent)==candidate
    candidate.write_bytes(b'wrong')
    with pytest.raises(ValueError,match='does not verify'):
        verified_prediction_shadow(manifest,parent)
    calls=[]
    original_topics=[*RAW_STEREO_TOPICS,'/bluerov2/imu','/stage2/feedback/odometry']
    runner=SimpleNamespace(TOPICS=original_topics,spawn=lambda *x: calls.append(x))
    with placement(runner,None,None,prediction_shadow=True):
        assert runner.TOPICS==original_topics[2:]
        for label in ('svin2','router'):
            runner.spawn(None,{},label,['unchanged'],{})
    assert runner.TOPICS is original_topics
    assert calls[0][-2:]==(['unchanged'],{'STAGE2_IMU_PREDICTION_SHADOW':'1'})
    assert calls[1][-2:]==(['unchanged'],{})


def test_raster_only_scales_pixel_quantities(tmp_path):
    xml = tmp_path/'robot.scn'
    xml.write_text(MODEL)
    yml = tmp_path/'svin2-application.yaml'
    yml.write_text('%YAML:1.0\n'+CAM+CAM+'camera_rate: 10\n')
    apply_stereo_raster(tmp_path,360)
    sensors = ET.parse(xml).findall('sensor')
    for i,sensor in enumerate(sensors):
        assert sensor.get('rate')=='10'
        assert sensor.find('specs').attrib==dict(resolution_x='480',resolution_y='360',horizontal_fov='75')
        assert sensor.find('origin').attrib==dict(xyz=('0 -.06 0' if i==0 else '0 .06 0'))
    text = yml.read_text()
    assert text.count('image_dimension: [480, 360]') == 2
    assert text.count('focal_length: [300.0, 300.0]') == 2
    assert text.count('principal_point: [240.0, 180.0]') == 2
    assert text.count('distortion_coefficients: [0.0, 0.0, 0.0, 0.0]') == 2
    assert text.endswith('camera_rate: 10\n')


def test_raster_fails_closed_on_calibration_schema_change():
    with pytest.raises(ValueError):
        scale_intrinsics(CAM.replace('[640, 480]','[1280, 720]')+CAM,360)


def test_native_resize_leaves_focal_and_principal_values_for_its_reader():
    revised = scale_intrinsics(CAM+CAM+'resizeFactor: 1.0\n',360,estimator_resize=True)
    assert revised.count('image_dimension: [480, 360]') == 2
    assert revised.count('focal_length: [400.0, 400.0]') == 2
    assert revised.count('principal_point: [320.0, 240.0]') == 2
    assert revised.endswith('resizeFactor: 0.75\n')


def test_raw_720p_internal_half_resize_keeps_raw_intrinsics_for_native_reader():
    raw = scale_intrinsics(CAM+CAM+'resizeFactor: 1.0\n',720)
    processed = scale_intrinsics(raw,360,estimator_resize=True,raw_height=720)
    assert processed.count('image_dimension: [640, 360]') == 2
    assert processed.count('focal_length: [800.0, 800.0]') == 2
    assert processed.count('principal_point: [640.0, 360.0]') == 2
    assert processed.endswith('resizeFactor: 0.5\n')


def test_720p_uses_square_pixels_and_does_not_resize_in_estimator(tmp_path):
    (tmp_path/'robot.scn').write_text(MODEL)
    yml = tmp_path/'svin2-application.yaml'
    yml.write_text('%YAML:1.0\n'+CAM+CAM+'resizeFactor: 1.0\n')
    apply_stereo_raster(tmp_path,720)
    for sensor in ET.parse(tmp_path/'robot.scn').findall('sensor'):
        assert sensor.get('rate')=='10'
        assert sensor.find('specs').attrib==dict(resolution_x='1280',resolution_y='720',horizontal_fov='75')
    actual = yml.read_text()
    assert actual.count('focal_length: [800.0, 800.0]') == 2
    assert actual.count('principal_point: [640.0, 360.0]') == 2
    assert actual.count('image_dimension: [1280, 720]') == 2
    assert actual.endswith('resizeFactor: 1.0\n')


def test_physics_snapshot_has_no_estimator_configuration(tmp_path):
    (tmp_path/'condition.yaml').write_text('case: B1\ncamera_profile: 480p\n')
    render = dict(physics_only=True, camera_height=None, estimator_image_height=None)
    snapshot_extra(tmp_path, 'truth', None, 1., None, render, {}, case='B1')
    assert not (tmp_path/'svin2-application.yaml').exists()
    assert json.loads((tmp_path/'hold_physics.json').read_text())['fixture_east_limit_m'] == 1.
    assert 'B1 free-body, scripted Joy, feedback=truth, not formal BR/H.' in (
        tmp_path/'station_hold_scope.txt').read_text()
    assert 'camera_profile: disabled_physics_probe' in (tmp_path/'condition.yaml').read_text()


def test_only_unchanged_sway_integral_is_carried_through_explicit_reset():
    class Controller:
        integral = [2.,-3.,4.,5.]
        previous_error = [6.,7.,8.,9.]

        def reset(self):
            self.integral = [0.]*4
            self.previous_error = [0.]*4

    ctrl = Controller()
    reset_velocity_integrators(ctrl,carry_sway=True)
    assert ctrl.integral == [0.,-3.,0.,0.]
    assert ctrl.previous_error == [0.]*4
    reset_velocity_integrators(ctrl)
    assert ctrl.integral == [0.]*4


def test_t5_snapshot_preserves_joint_current_profile(tmp_path):
    original = yaml.safe_load((ROOT/'stage1/config/T5.yaml').read_text())
    (tmp_path/'condition.yaml').write_text(yaml.safe_dump({**original,'camera_profile':'480p'}))
    render = dict(physics_only=True,camera_height=None,estimator_image_height=None)
    snapshot_extra(tmp_path,'truth',None,1.,None,render,{},case='T5')
    physics = json.loads((tmp_path/'hold_physics.json').read_text())
    assert physics['variable_current'] == original['current']
    assert physics['fixture_east_limit_m'] == 1.
    assert (tmp_path/'stage1_current_profile.py').read_bytes()==(ROOT/'stage1/tools/current_profile.py').read_bytes()


def test_rendered_t5_snapshot_preserves_optical_current_and_feedback_contract(tmp_path):
    source = ROOT/'stage1/config/T5.yaml'
    original = yaml.safe_load(source.read_text())
    condition = tmp_path/'condition.yaml'
    condition.write_text(yaml.safe_dump({**original,'camera_profile':'480p'}))
    (tmp_path/'robot.scn').write_text(MODEL)
    (tmp_path/'svin2-application.yaml').write_text('%YAML:1.0\n'+CAM+CAM+'resizeFactor: 1.0\n')
    lane = dict(rendered_t5=True,camera_height=720,estimator_image_height=720)
    snapshot_extra(tmp_path,'svin2',None,.60,None,lane,{},case='T5')
    profile = json.loads((tmp_path/'hold_physics.json').read_text())
    assert profile['rendered_t5'] is True
    assert profile['variable_current'] == original['current']
    assert 'carry_crossflow_return' not in profile
    assert (tmp_path/'stage1_T5.yaml').read_bytes()==source.read_bytes()
    assert yaml.safe_load(condition.read_text()) == {**original,'camera_profile':'720p'}
    assert 'Truth recorded for offline evaluation only.' in (tmp_path/'station_hold_scope.txt').read_text()
    assert 'image_dimension: [1280, 720]' in (tmp_path/'svin2-application.yaml').read_text()


def test_rendered_t5_crossflow_flags_are_explicit_cli_options(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(sys,'argv',['hold','--sequence','1','--domain','215','--case','T5',
        '--rendered-t5','--camera-height','720','--feedback-source','svin2',
        '--carry-crossflow-integral','--carry-crossflow-return','--evidence-root',str(tmp_path/'missing')])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code==2
    assert '--evidence-root must be an existing directory' in capsys.readouterr().err


@pytest.mark.parametrize('pinned',[False,True])
def test_rendered_t5_forwards_only_explicit_native_pin_and_snapshots_scope(tmp_path, monkeypatch, pinned):
    actual = {}
    def capture(profile, **options):
        actual.update(profile=profile,options=options)
        return 7

    monkeypatch.setitem(sys.modules,'run_comparison',SimpleNamespace(main=capture,spawn=lambda *_:None))
    monkeypatch.setattr(sys,'argv',['hold','--sequence','4','--domain','215','--case','T5',
        '--rendered-t5','--camera-height','720','--feedback-source','svin2',
        '--evidence-root',str(tmp_path),*(['--bench-pinned-prefix'] if pinned else [])])
    assert main()==7
    assert actual['profile'].count('--bench-pinned-prefix')==int(pinned)
    assert actual['options']['allow_rendered_t5'] and not actual['options']['headless_truth']

    original = yaml.safe_load((ROOT/'stage1/config/T5.yaml').read_text())
    (tmp_path/'condition.yaml').write_text(yaml.safe_dump({**original,'camera_profile':'480p'}))
    (tmp_path/'robot.scn').write_text(MODEL)
    (tmp_path/'svin2-application.yaml').write_text('%YAML:1.0\n'+CAM+CAM+'resizeFactor: 1.0\n')
    actual['options']['snapshot_extra'](tmp_path)
    assert json.loads((tmp_path/'render_lane.json').read_text())['bench_pinned_prefix'] is pinned
    scope = (tmp_path/'station_hold_scope.txt').read_text()
    assert ('native constraints must end before support release' in scope) is pinned


@pytest.mark.parametrize('resume_token,expected', [((10,'epoch'), 'release'),
    ((11,'epoch'),None),((10,'other'),None),(None,None)])
def test_rendered_crossflow_release_can_only_cross_same_pending_joy_and_epoch(resume_token, expected):
    pytest.importorskip('rclpy')
    from hold_smoke_pilot import HoldSmoke
    from station_hold import HoldCommand

    state=SimpleNamespace(carry_crossflow_integral=True,rendered_t5=True,last_mode='manual',
                          crossflow_release_token=None)
    joy=SimpleNamespace(stamp_ns=10)
    pose=SimpleNamespace(epoch='epoch')
    waiting=HoldCommand('brake','awaiting_release_pose',reset_integrators=True)
    assert HoldSmoke.crossflow_release_transfer(state,waiting,pose,joy)=='release_wait'
    assert state.crossflow_release_token==(10,'epoch') and waiting.target is None
    state.last_mode='brake'
    state.crossflow_release_token=resume_token
    locked=HoldCommand('brake','locked_on_release',reset_integrators=True)
    assert HoldSmoke.crossflow_release_transfer(state,locked,pose,joy)==expected
    assert state.crossflow_release_token is None
    assert HoldSmoke.crossflow_release_transfer(state,locked,pose,joy) is None


def test_crossflow_feedback_gap_cancels_pending_transfer_and_clears_all_integral_state():
    pytest.importorskip('rclpy')
    from hold_smoke_pilot import HoldSmoke

    resets=[]
    state=SimpleNamespace(crossflow_release_token=(10,'epoch'),z_integral=1.,
                          velocity=SimpleNamespace(reset=lambda:resets.append('reset')))
    HoldSmoke.cancel_crossflow_release(state)
    assert state.crossflow_release_token is None and state.z_integral==0. and resets==['reset']


@pytest.mark.parametrize('changes', [{'jerlov':0.1}, {'current':{'seed':1}}, {'case':'B0'}])
def test_rendered_t5_rejects_mismatched_condition(tmp_path, changes):
    condition = yaml.safe_load((ROOT/'stage1/config/T5.yaml').read_text())
    if 'current' in changes:
        changes = {'current': {**condition['current'], **changes['current']}}
    (tmp_path/'condition.yaml').write_text(yaml.safe_dump({**condition,**changes,'camera_profile':'480p'}))
    lane = dict(rendered_t5=True,camera_height=720,estimator_image_height=720)
    with pytest.raises(ValueError,match='canonical optical and joint-current'):
        snapshot_extra(tmp_path,'svin2',None,.60,None,lane,{},case='T5')


@pytest.mark.parametrize('args,reason',[(('--case','T5'),'physics-only probe'),
    (('--case','T5','--rendered-t5','--camera-height','720'),'SVIn2 feedback'),
    (('--case','T5','--rendered-t5','--feedback-source','svin2'),'native 720p'),
    (('--case','B0','--rendered-t5','--camera-height','720','--feedback-source','svin2'),'--case T5'),
    (('--case','B0','--feedback-source','svin2','--carry-crossflow-integral'),'already-flowing'),
    (('--case','B0','--feedback-source','svin2','--bench-pinned-prefix'),'opt-in rendered T5 SVIn2'),
    (('--case','T5','--physics-only','--bench-pinned-prefix'),'opt-in rendered T5 SVIn2'),
    (('--case','T5','--rendered-t5','--camera-height','720','--feedback-source','svin2',
      '--carry-crossflow-return'),'requires the T5'),
    (('--case','B1','--physics-only','--current-after-hold','--carry-crossflow-integral'),'already-flowing'),
    (('--case','B0','--physics-only','--carry-crossflow-integral'),'already-flowing'),
    (('--case','B1','--physics-only','--carry-crossflow-integral','--carry-crossflow-return'),'requires the T5'),
    (('--case','T5','--physics-only','--carry-crossflow-return'),'requires the T5')])
def test_no_graphics_or_wrong_case_with_truth_only_diagnostics(monkeypatch,capsys,args,reason):
    monkeypatch.setattr(sys,'argv',['hold','--sequence','1','--domain','215',*args])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code==2
    assert reason in capsys.readouterr().err


def test_flow_score_requires_exact_ack_identity_strictly_before_joy_release(tmp_path):
    rows = [dict(event='variable_current_requested',step=i,source_ns=t,velocity_ned_mps=[0.,.30,0.])
            for i,t in enumerate((10,20,30))]
    rows.extend([dict(event='variable_current_applied',step=i,source_ns=t+1,
                      request_source_ns=t,velocity_ned_mps=[0.,v,0.])
                 for i,t,v in ((0,10,.30),(1,20,.29),(2,30,.30))])
    rows.append(dict(event='hold_sample',mode='brake',reason='locked_on_release',source_ns=35,
                     lock_stamp_ns=30,velocity_ne_mps=[.30,0.],wrench_frd=[0.,-5.,0.,0.],filtered_speed_mps=.30))
    (tmp_path/'pilot.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    write_pre_release_flow_score(tmp_path)
    result = json.loads((tmp_path/'pre_release_flow_score.json').read_text())
    assert result['applied_matched_updates']==2
    assert result['applied_updates_before_joy_release']==1


def test_rendered_flow_score_never_labels_estimate_as_truth(tmp_path):
    (tmp_path/'pilot.jsonl').write_text(json.dumps({'event':'run_failed','reason':'test'})+'\n')
    score = write_pre_release_flow_score(tmp_path,feedback_source='svin2')
    assert score['feedback_source']=='svin2'
    assert 'SVIn2 feedback only' in score['scope']
    assert score['terminal_failure']=='test'


def test_b1_disturbance_starts_at_zero_in_frozen_world(tmp_path):
    world = tmp_path/'world.scn'
    world.write_text('<world><current type="uniform"><velocity xyz="0.0 0.3 0.0"/>'
                     '<ros_subscriber velocity="/stage1/current/velocity"/></current></world>')
    condition = tmp_path/'condition.yaml'
    condition.write_text('case: B1\ncamera_profile: 480p\ncurrent:\n  ned_mps: [0.0, 0.3, 0.0]\n')
    render = dict(physics_only=True, camera_height=None, estimator_image_height=None, current_after_hold=True)
    snapshot_extra(tmp_path,'truth',None,1.,None,render,{},case='B1')
    model = ET.parse(world)
    assert model.find('.//velocity').get('xyz') == '0.0 0.0 0.0'
    assert model.find('.//ros_subscriber').get('velocity') == '/stage1/current/velocity'
    config = yaml.safe_load(condition.read_text())
    assert config['current']['ned_mps'] == [0.,0.,0.]
    assert config['camera_profile'] == 'disabled_physics_probe'
    physics = json.loads((tmp_path/'hold_physics.json').read_text())
    assert physics['fixture_east_limit_m'] == 1.
    assert physics['current_after_hold'] == dict(target_ned_mps=[0.,.3,0.],
                                                 trigger='first_eligible_hold_tick',formal_h3=False)
    with pytest.raises(ValueError, match='existing surveyed B1 current'):
        prepare_current_step(tmp_path)


def test_disturbance_reports_actual_rebrake_without_claiming_pass(tmp_path):
    request = dict(event='disturbance_requested',source_ns=20,mode='hold',lock_stamp_ns=10,
                   velocity_ned_mps=[0.,.3,0.])
    applied = dict(event='disturbance_observed',source_ns=25,request_source_ns=20,lock_stamp_ns=10,
                   velocity_ned_mps=[0.,.3,0.])
    samples = [dict(event='hold_sample',source_ns=n,mode=mode,lock_stamp_ns=10,ne_m=[0.,e],
                    lock_ne_m=[0.,0.]) for n,mode,e in ((21,'hold',.5),(28,'hold',.1),(30,'brake',.2))]
    rows = [request,*samples[:1],applied,*samples[1:],dict(event='run_failed',reason='brake_timeout')]
    (tmp_path/'pilot.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    write_disturbance_score(tmp_path)
    result = json.loads((tmp_path/'disturbance_score.json').read_text())
    assert result['bridge_applied_confirmed'] is True
    assert result['post_application_modes'] == ['hold','brake']
    assert result['peak_horizontal_error_m'] == pytest.approx(.2)
    assert result['failure_reason'] == 'brake_timeout'


@pytest.mark.parametrize('options', [
    ['--physics-only', '--feedback-source', 'svin2'],
    ['--physics-only', '--camera-height', '720'],
    ['--case', 'B1'],
    ['--thrust-clock-build', 'outside-physics.json'],
    ['--wall-timeout-s', '301'],
    ['--physics-only', '--case', 'B0', '--current-after-hold'],
    ['--physics-only', '--case', 'B1', '--feedback-source', 'svin2', '--current-after-hold'],
    ['--feedback-source', 'svin2', '--camera-height', '480', '--demo-estimator-budget'],
])
def test_control_only_options_cannot_change_estimator_or_rendered_lane(monkeypatch, options):
    monkeypatch.setattr(sys, 'argv', ['runner', '--sequence', '1', '--domain', '209', *options])
    with pytest.raises(SystemExit) as rejected:
        main()
    assert rejected.value.code == 2
