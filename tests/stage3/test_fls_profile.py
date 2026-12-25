import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
import fls_profile as profile
from run_b0_live_opti_acoustic import install_sonar
import pillar_corner_ranges as corners
from audit_fls_history import audit


def test_fls_snapshot_and_contamination(tmp_path):
    path=tmp_path/'robot.scn'
    robot=ET.Element('robot')
    for name,kind,topic in [('camera_left','camera','stereo/left'),('camera_right','camera','stereo/right'),
                            ('imu','imu','imu'),('pressure','pressure','pressure')]:
        sensor=ET.SubElement(robot,'sensor',name=name,type=kind)
        ET.SubElement(sensor,'ros_publisher',topic='/bluerov2/'+topic)
    for legacy in ('dvl','msis','usbl'):
        ET.SubElement(robot,'sensor',name=legacy,type=legacy)
    path.write_text('<scenario>'+ET.tostring(robot,encoding='unicode')+'</scenario>')
    install_sonar(path,rate_hz=4)
    corners.install(path)
    cfg=tmp_path/'svin2-application.yaml'
    cfg.write_text('%YAML:1.0\nisSonarUsed: true\nsonar_params:\n  foo: 1\nisDepthUsed: true\n')
    (tmp_path/'condition.yaml').write_text('msis_preview: off\ncase: B0\n')
    topics=profile.recording([profile.LEGACY_TOPIC,*corners.TOPICS.values()])
    profile.prepare(tmp_path,topics,corners=True,hz=4)
    assert not (tmp_path/"fls_monitor.py").exists()
    assert not json.loads((tmp_path/'sensor-profile.json').read_text())['native_sonar_factors']
    assert 'msis' not in (tmp_path/'condition.yaml').read_text()
    for wrong in [topics[:-1],topics+[profile.LEGACY_TOPIC],topics+[profile.FLS_TOPIC],topics[1:]]:
        with pytest.raises(ValueError):
            profile.validate(tmp_path,wrong,True,4)
    old=cfg.read_text()
    cfg.write_text(old.replace('false','true'))
    with pytest.raises(ValueError):
        profile.validate(tmp_path,topics,True,4)
    cfg.write_text(old)
    path.write_text(path.read_text().replace('type="imu"','type="msis"'))
    with pytest.raises(ValueError):
        profile.validate(tmp_path,topics,True,4)


def test_estimator_is_explicit(tmp_path):
    for mode in ('vio','fusion'):
        with pytest.raises(ValueError):
            profile.check_estimator(mode)
    profile.check_estimator('vio-pressure')
    cmd=[f'config_filename:={tmp_path}/svin2-application.yaml',
         'camera0:=/bluerov2/stereo/left/image_color','camera1:=/bluerov2/stereo/right/image_color',
         'imu:=/bluerov2/imu','depth_pressure_topic:=/stage2/feedback/svin2_pressure']
    legacy=[v for param in profile.LEGACY_PARAMS for v in ('-p',param)]
    assert profile.native_command(cmd+legacy,tmp_path)==cmd
    for bad in [cmd[:-1],cmd+['-p','sonar_beam_topic:=/other'],cmd+['imu:=/other']]:
        with pytest.raises(ValueError):
            profile.native_command(bad,tmp_path)


@pytest.mark.parametrize('topic',[profile.LEGACY_TOPIC,'/bluerov2/ping360','/bluerov2/dvl','/usbl'])
def test_preflight_rejects_legacy_sensor_streams(topic):
    with pytest.raises(ValueError):
        profile.validate_topics([profile.FLS_TOPIC,topic])
    with pytest.raises(ValueError,match='forbidden native sensor'):
        profile.native_command(['-r','input:='+topic],Path('config_snapshot'))


def test_history_counts_only_task_frames(tmp_path):
    (tmp_path/'pilot.jsonl').write_text('{"event":"task_started","source_ns":10}\n{"event":"run_failed","source_ns":12}\n')
    log=tmp_path/'run.log'
    log.write_text('[SVIN_SONAR_CONFIG] topic='+profile.LEGACY_TOPIC+'\n')
    assert audit(tmp_path)['msis_task'] is None
    with log.open('a') as stream:
        for t in (9,10,11,12):
            print('[STAGE2_SONAR_FACTOR] frame_ns='+str(t),file=stream)
    row=audit(tmp_path)
    assert (row['native_logged'],row['msis_task'],row['failed'])==(4,2,True)


@pytest.mark.parametrize('rate,physics',[(50,100),(50,200),(200,200)])
def test_same_white_noise_density(tmp_path,rate,physics):
    import yaml
    scene=tmp_path/'robot.scn'
    scene.write_text('<robot><sensor type="imu" rate="50"><noise angular_velocity=".001 .001 .001" '
                     'linear_acceleration=".005 .005 .005"/></sensor></robot>')
    app=tmp_path/'svin2-application.yaml'
    app.write_text('%YAML:1.0\nimu_params:\n  imu_rate: 50\n  sigma_g_c: 0.0001414213562373095\n'
                   '  sigma_a_c: 0.0007071067811865475\n')
    (tmp_path/'sensor-profile.json').write_text('{}')
    profile.configure_imu(tmp_path,rate,physics)
    sensor=ET.parse(scene).find('.//sensor')
    assert int(sensor.get('rate'))==rate
    cfg=yaml.safe_load(app.read_text().split('\n',1)[1])['imu_params']
    assert cfg['imu_rate']==rate
    for field,key in [('angular_velocity','sigma_g_c'),('linear_acceleration','sigma_a_c')]:
        assert [float(v)/rate**.5 for v in sensor.find('noise').get(field).split()]==pytest.approx([cfg[key]]*3)


def test_refuse_imu_faster_than_physics(tmp_path):
    with pytest.raises(ValueError,match='physical steps'):
        profile.configure_imu(tmp_path,200,100)


@pytest.mark.parametrize('hz', [10, 15, 20, 30])
def test_stereo_clocks(tmp_path, hz):
    scene = tmp_path/'robot.scn'
    scene.write_text('<robot>' + ''.join(
        f'<sensor name="camera_{eye}" type="camera" rate="10">'
        '<specs resolution_x="1280" resolution_y="720"/></sensor>'
        for eye in ('left', 'right')) + '</robot>')
    app = tmp_path/'svin2-application.yaml'
    app.write_text('  camera_rate: 10\n  publish_rate: 10\n  imu_rate: 200\n')
    manifest = tmp_path/'sensor-profile.json'
    manifest.write_text('{"rate_hz":20}')
    with pytest.raises(ValueError, match='unsupported'):
        profile.configure_stereo(tmp_path, 25)
    profile.configure_stereo(tmp_path, hz)
    assert [cam.get('rate') for cam in ET.parse(scene).findall('sensor')] == [str(hz)]*2
    assert app.read_text() == f'  camera_rate: {hz}\n  publish_rate: {hz}\n  imu_rate: 200\n'
    assert json.loads(manifest.read_text()) == dict(rate_hz=20, camera_hz=hz, requested_publish_hz=hz)
    scene.write_text('<robot/>')
    with pytest.raises(ValueError, match='stereo pair'):
        profile.configure_stereo(tmp_path, hz)
