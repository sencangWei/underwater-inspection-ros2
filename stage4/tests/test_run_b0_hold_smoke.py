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


@pytest.mark.parametrize('args,reason',[(('--case','T5'),'physics-only probe'),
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
