import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import fls_free
import fls_profile as profile
import sonar_hardware as hardware
from live_opti_acoustic_cloud import fan_directions


def _base_robot(tmp_path):
    path = tmp_path / 'robot.scn'
    robot = ET.Element('robot')
    for name, kind, topic in [('camera_left', 'camera', 'stereo/left'),
                              ('camera_right', 'camera', 'stereo/right'),
                              ('imu', 'imu', 'imu'),
                              ('pressure', 'pressure', 'pressure')]:
        sensor = ET.SubElement(robot, 'sensor', name=name, type=kind)
        ET.SubElement(sensor, 'ros_publisher', topic='/bluerov2/' + topic)
    ET.SubElement(robot, 'sensor', name='msis', type='msis')
    path.write_text('<scenario>' + ET.tostring(robot, encoding='unicode') + '</scenario>')
    return path


def test_echo_omniscan3d_layout_installs_both_sonars(tmp_path):
    path = _base_robot(tmp_path)
    layout = hardware.install(path, 'echo_omniscan3d')
    loaded = hardware.read_layout(path)
    assert loaded.profile == 'echo_omniscan3d'
    assert loaded.recording_topics == (
        '/bluerov2/optical_acoustic_fls/image',
        '/bluerov2/omniscan3d/port/image',
        '/bluerov2/omniscan3d/stbd/image')
    echo = loaded.fls
    assert echo.frame == 'bluerov2/optical_acoustic_fls'
    assert [spec.frame for spec in loaded.omniscan] == [
        'bluerov2/omniscan3d_port', 'bluerov2/omniscan3d_stbd']
    assert (echo.beams, echo.bins, echo.horizontal_fov, echo.vertical_fov) == (256, 256, 120., 1.)
    assert (echo.range_min, echo.range_max, echo.rate_hz, echo.hardware_rate_hz) == (.2, 30., 10., 25.)
    assert len(loaded.omniscan) == 2
    for spec in loaded.omniscan:
        assert (spec.beams, spec.bins, spec.horizontal_fov, spec.vertical_fov) == (128, 256, 90., .8)
        assert (spec.range_min, spec.range_max, spec.rate_hz, spec.hardware_rate_hz) == (.5, 30., 10., 20.)
        assert spec.xyz == (0., 0., .22)
    assert ET.parse(path).findall(".//sensor[@type='msis']") == []
    assert len(ET.parse(path).findall(".//sensor[@type='fls']")) == 3


def test_echo_and_omniscan_mounts_have_expected_axes(tmp_path):
    path = _base_robot(tmp_path)
    layout = hardware.install(path, 'echo_omniscan3d')
    p, r = hardware.mount(layout.fls)
    assert p == pytest.approx((.24, 0., -.04))
    # Echo boresight points forward; 120 deg fan is horizontal.
    assert r.apply([0., 0., 1.]) == pytest.approx((1., 0., 0.), abs=1e-9)
    directions = fan_directions(layout.fls.beams, layout.fls.horizontal_fov)
    world = r.apply(directions)
    assert np.allclose(world[:, 2], 0., atol=1e-9)
    assert world[:, 0].min() < .6 and world[:, 1].max() > .8
    # Omniscan 3D dual fans share an underside-centre mount and look 45 deg
    # forward-outward (port forward-left, stbd forward-right), 12 deg down.
    for spec, side in zip(layout.omniscan, ('port', 'stbd')):
        p, r = hardware.mount(spec)
        assert p == pytest.approx((0., 0., -.22))
        boresight = r.apply([0., 0., 1.])  # FLU: x forward, y left, z up
        assert boresight[0] == pytest.approx(.6916548, abs=1e-5)
        assert boresight[1] == pytest.approx({'port': .6916548, 'stbd': -.6916548}[side], abs=1e-5)
        assert boresight[2] == pytest.approx(-.2079117, abs=1e-5)  # 12 deg down


def test_layout_reader_rejects_missing_omniscan_stream(tmp_path):
    path = _base_robot(tmp_path)
    hardware.install(path, 'echo_omniscan3d')
    tree = ET.parse(path)
    robot = tree.getroot().find('robot')
    robot.remove(robot.find("sensor[@name='omniscan3d_port']"))
    tree.write(path, encoding='utf-8', xml_declaration=True)
    with pytest.raises(ValueError):
        hardware.read_layout(path)


def test_echo_recording_requires_both_side_scan_topics():
    topics = ['/stage3/map/cloud_map']
    out = profile.recording(topics, profile='echo_omniscan3d')
    assert out == topics + [profile.FLS_TOPIC, *hardware.OMNISCAN3D_TOPICS]
    with pytest.raises(ValueError):
        profile.validate_topics([profile.FLS_TOPIC], profile='echo_omniscan3d')
    with pytest.raises(ValueError):
        profile.validate_topics([profile.FLS_TOPIC, *hardware.OMNISCAN3D_TOPICS], profile='legacy')


def test_fls_free_accepts_echo_shape_but_keeps_legacy_default():
    shape = (256, 256)
    image = np.zeros(shape, dtype=np.uint8)
    image[128, [10, 11, 12]] = 50
    limits = fls_free.free_ranges(image, shape=shape, min_range=.2,
                                  max_range=30., neighbor_bins=2)
    assert limits.shape == (256,)
    assert limits[11] == pytest.approx(.2 + 127 * (29.8 / 256) - fls_free.MARGIN_M)
    with pytest.raises(ValueError):
        fls_free.free_ranges(image)


def test_prepare_accepts_echo_omniscan3d_snapshot(tmp_path):
    path = _base_robot(tmp_path)
    hardware.install(path, 'echo_omniscan3d')
    cfg = tmp_path / 'svin2-application.yaml'
    cfg.write_text('%YAML:1.0\nisSonarUsed: true\nsonar_params:\n  foo: 1\nisDepthUsed: true\n')
    (tmp_path / 'condition.yaml').write_text('msis_preview: off\ncase: B0\n')
    topics = profile.recording(['/stage3/map/cloud_map'], profile='echo_omniscan3d')
    profile.prepare(tmp_path, topics, profile='echo_omniscan3d')
    manifest = json.loads((tmp_path / 'sensor-profile.json').read_text())
    assert manifest['sonar_profile'] == 'echo_omniscan3d'
    assert manifest['rate_hz'] == 10.
    assert manifest['sonar_layout']['profile'] == 'echo_omniscan3d'
    assert len(manifest['sonar_layout']['sensors']) == 3
    assert 'sonar_params' not in cfg.read_text()
