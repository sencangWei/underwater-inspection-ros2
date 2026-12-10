from pathlib import Path
import json
import sys
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run_b0_hold_smoke import apply_stereo_raster, main, scale_intrinsics, snapshot_extra


CAM = '''    image_dimension: [640, 480]
    distortion_coefficients: [0.0, 0.0, 0.0, 0.0]
    focal_length: [400.0, 400.0]
    principal_point: [320.0, 240.0]
'''
MODEL = '''<robot>
<sensor name="camera_left" rate="10"><specs resolution_x="640" resolution_y="480" horizontal_fov="75"/><origin xyz="0 -.06 0"/></sensor>
<sensor name="camera_right" rate="10"><specs resolution_x="640" resolution_y="480" horizontal_fov="75"/><origin xyz="0 .06 0"/></sensor>
</robot>'''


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


@pytest.mark.parametrize('options', [
    ['--physics-only', '--feedback-source', 'svin2'],
    ['--physics-only', '--camera-height', '720'],
    ['--case', 'B1'],
    ['--thrust-clock-build', 'outside-physics.json'],
    ['--wall-timeout-s', '301'],
])
def test_control_only_options_cannot_change_estimator_or_rendered_lane(monkeypatch, options):
    monkeypatch.setattr(sys, 'argv', ['runner', '--sequence', '1', '--domain', '209', *options])
    with pytest.raises(SystemExit) as rejected:
        main()
    assert rejected.value.code == 2
