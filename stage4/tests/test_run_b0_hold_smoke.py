from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from run_b0_hold_smoke import apply_stereo_raster, scale_intrinsics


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
