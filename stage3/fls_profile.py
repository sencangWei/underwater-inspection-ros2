"""FLS mapping with stereo/inertial/pressure localization. Native orbit factors are opt-in."""
import json
import re
import shutil
from xml.etree import ElementTree as ET

import yaml

import sonar_hardware

FLS_TOPIC = sonar_hardware.FLS_TOPIC
OMNISCAN3D_TOPICS = sonar_hardware.OMNISCAN3D_TOPICS
LEGACY_TOPIC = '/bluerov2/msis/last_beam'
FORBIDDEN = re.compile(r'msis|ping360|(?:^|[/_])(dvl|usbl)(?:[/_]|$)', re.I)
LEGACY_PARAMS = {
    'sonar_beam_model:=stonefish_msis_b0', 'sonar_beam_frame:=bluerov2/msis',
    'sonar_beam_threshold_u8:=18', 'sonar_beam_near_limit_m:=8.0',
    'sonar_beam_min_run:=3', 'sonar_beam_trace:=true',
}


def check_estimator(mode):
    if mode != 'vio-pressure':
        raise ValueError('FLS image factors are not implemented in native SVIn2. '
                         'Only --pillar-estimator vio-pressure is available for FLS mapping.')


def remove_inherited_sensors(robot):
    for sensor in robot.findall('sensor'):
        if sensor.get('type') in ('msis','dvl','usbl'):
            robot.remove(sensor)


def _layout(profile):
    try:
        return sonar_hardware.layout_for(profile)
    except ValueError:
        raise ValueError(f'unknown sonar profile: {profile}') from None


def _other_profile_topics(profile):
    mine = set(_layout(profile).recording_topics)
    return {topic for name in sonar_hardware.PROFILES if name != profile
            for topic in _layout(name).recording_topics} - mine


def recording(topics, *, profile='legacy'):
    out=[topic for topic in topics if topic!=LEGACY_TOPIC]
    for topic in _layout(profile).recording_topics:
        if topic not in out:
            out.append(topic)
    validate_topics(out, profile=profile)
    return out


def validate_topics(topics, *, profile='legacy'):
    required = _layout(profile).recording_topics
    if any(topics.count(topic) != 1 for topic in required) or any(FORBIDDEN.search(t) for t in topics):
        raise ValueError(f'{profile} recording requires each sonar stream exactly once and no legacy sensors')
    if any(topic in topics for topic in _other_profile_topics(profile)):
        raise ValueError(f'{profile} profile does not publish streams of another sonar profile')


def native_command(argv, conf):
    # The frozen phase-2 harness always builds these six MSIS options.
    # Only remove that exact legacy block. Reject any unexpected overrides.
    cmd=[]
    i=0
    while i<len(argv):
        if argv[i]=='-p' and i+1<len(argv) and argv[i+1] in LEGACY_PARAMS:
            i+=2
        else:
            cmd.append(argv[i])
            i+=1
    if any('sonar_beam' in str(x) or FORBIDDEN.search(str(x)) for x in cmd):
        raise ValueError('forbidden native sensor argument')
    for expected in (f'config_filename:={conf}/svin2-application.yaml',
                     'camera0:=/bluerov2/stereo/left/image_color',
                     'camera1:=/bluerov2/stereo/right/image_color','imu:=/bluerov2/imu',
                     'depth_pressure_topic:=/stage2/feedback/svin2_pressure'):
        if [x for x in cmd if str(x).startswith(expected.split(':=')[0]+':=')]!=[expected]:
            raise ValueError(f'unexpected estimator input: {expected}')
    return cmd


def validate(conf, topics, corners, hz=None):
    tree=ET.parse(conf/'robot.scn')
    sensors=tree.findall('.//sensor')
    names={s.get('name'):s for s in sensors}
    if len(names)!=len(sensors):
        raise ValueError('duplicate sensor name')
    for s in sensors:
        if any(FORBIDDEN.search(v) for item in s.iter() for v in item.attrib.values()):
            raise ValueError('legacy sensor in FLS scenario')
    layout=sonar_hardware.read_layout(conf/'robot.scn')
    validate_topics(topics, profile=layout.profile)
    if hz is None:
        hz=layout.fls.rate_hz
    from pillar_corner_ranges import TOPICS
    expected={'camera_left':'camera','camera_right':'camera','imu':'imu',
              'pressure':'pressure','optical_acoustic_fls':'fls'}
    expected.update({spec.name:'fls' for spec in layout.omniscan})
    if corners:
        expected.update({'corner_'+k:'multibeam' for k in TOPICS})
    if any(k not in names or names[k].get('type')!=v for k,v in expected.items()):
        raise ValueError('incomplete FLS sensor set')
    fls_count=sum(s.get('type')=='fls' for s in sensors)
    if fls_count!=len(layout.sensors):
        raise ValueError('ambiguous FLS origin')
    for name,topic in (('camera_left','stereo/left'),('camera_right','stereo/right'),
                       ('imu','imu'),('pressure','pressure')):
        actual=names[name].find('ros_publisher').get('topic').replace('$(arg vehicle_name)','bluerov2')
        if actual!='/bluerov2/'+topic:
            raise ValueError(f'unexpected publisher for {name}')
    fls=names['optical_acoustic_fls']
    if float(fls.get('rate'))!=hz:
        raise ValueError('FLS rate mismatch')
    for spec in layout.sensors:
        if topics.count(spec.topic)!=1:
            raise ValueError(f'sonar stream missing from recording: {spec.topic}')
    for key,topic in TOPICS.items():
        if corners and (names['corner_'+key].find('ros_publisher').get('topic')!=topic
                        or topics.count(topic)!=1):
            raise ValueError('corner sensor or recorder mismatch')
    cfg=yaml.safe_load((conf/'svin2-application.yaml').read_text().split('\n',1)[1])
    if cfg.get('isSonarUsed') is not False or 'sonar_params' in cfg or cfg.get('isDepthUsed') is not True:
        raise ValueError('unexpected SVIn2 sensor flags')


def prepare(conf, topics, *, corners=False, hz=None, live_orbit=False, profile=None):
    """Only called on a newly generated snapshot, never on recorded evidence."""
    layout=sonar_hardware.read_layout(conf/'robot.scn')
    if profile is not None and profile!=layout.profile:
        raise ValueError(f'sonar profile mismatch: requested {profile}, scene is {layout.profile}')
    if hz is None:
        hz=layout.fls.rate_hz
    application=conf/'svin2-application.yaml'
    data=application.read_text()
    if not data.startswith('%YAML:1.0\n') or data.count('\nisSonarUsed: true\n')!=1:
        raise ValueError('unexpected base estimator YAML')
    data=data.replace('\nisSonarUsed: true\n','\nisSonarUsed: false\n')
    data=re.sub(r'(?m)^sonar_params:\n(?:[ \t]+[^\n]*\n?)*','',data)
    application.write_text(data)
    condition=conf/'condition.yaml'
    params=yaml.safe_load(condition.read_text())
    condition.write_text(yaml.safe_dump({k:v for k,v in params.items() if not k.startswith('msis_')},sort_keys=False))
    validate(conf,topics,corners,hz)
    manifest=dict(localization='SVIn2 stereo + IMU + pressure',native_sonar_factors=False,
                  fls=layout.fls.topic,rate_hz=hz,corner_role='avoidance only' if corners else 'absent',
                  recorded_topics=topics,sonar_profile=layout.profile,
                  sonar_layout=layout.as_dict())
    if live_orbit:
        manifest.update(localization='SVIn2 stereo + IMU + pressure + adaptive FLS orbit',
                        native_sonar_factors=True)
    (conf/'sensor-profile.json').write_text(json.dumps(manifest,indent=2)+'\n')
    shutil.copy2(__file__,conf/'fls_profile.py')
    shutil.copy2(sonar_hardware.__file__,conf/'sonar_hardware.py')
    print('FLS profile:',manifest['localization'],flush=True)


def finish(out):
    """Attach the effective profile only to the new run, including failed launches."""
    if not out.exists():
        out=out.with_name(out.name+'_failed')
    summary=out/'summary.json'
    profile=out/'config_snapshot/sensor-profile.json'
    if summary.is_file() and profile.is_file():
        data=json.loads(summary.read_text())
        for key in ('ping360_relative','msis_sector_bins','imu_conditioned_msis','msis_beam_rate_hz'):
            data.pop(key,None)
        data['sensor_profile']=json.loads(profile.read_text())
        summary.write_text(json.dumps(data,indent=2)+'\n')


def configure_imu(conf, imu_hz, physics_hz):
    """B0 only. Hold continuous white-noise density fixed across sample rates."""
    from math import isclose, sqrt
    if imu_hz not in (50, 200) or physics_hz not in (100, 200) or physics_hz % imu_hz:
        raise ValueError('IMU requires an integral number of physical steps per sample')
    scene = conf/'robot.scn'
    tree = ET.parse(scene)
    imu, = tree.findall(".//sensor[@type='imu']")
    app = conf/'svin2-application.yaml'
    data = app.read_text()
    params = yaml.safe_load(data.split('\n',1)[1])['imu_params']
    if float(imu.get('rate')) != 50 or params['imu_rate'] != 50 or data.count('  imu_rate: 50\n') != 1:
        raise ValueError('unexpected baseline IMU configuration')
    noise = imu.find('noise')
    for attr, key in [('angular_velocity','sigma_g_c'),('linear_acceleration','sigma_a_c')]:
        sigma = list(map(float,noise.get(attr).split()))
        if len(sigma)!=3 or not all(isclose(v/sqrt(50),params[key]) for v in sigma):
            raise ValueError('baseline IMU density mismatch')
        noise.set(attr,' '.join([f'{params[key]*sqrt(imu_hz):.12g}']*3))
    imu.set('rate',str(imu_hz))
    tree.write(scene,encoding='utf-8',xml_declaration=True)
    data = re.sub(r'^# Intended per-sample Stonefish IMU .*$',
                  f'# Stonefish {imu_hz} Hz, white noise stddev = density * sqrt(rate). Simulation only.',
                  data,flags=re.MULTILINE)
    app.write_text(data.replace('  imu_rate: 50\n',f'  imu_rate: {imu_hz}\n'))
    profile = conf/'sensor-profile.json'
    manifest = json.loads(profile.read_text())
    manifest.update(imu_hz=imu_hz, physics_hz=physics_hz, imu_noise=noise.attrib)
    profile.write_text(json.dumps(manifest,indent=2)+'\n')


def configure_stereo(conf, hz):
    """Keep the rendered stereo pair, estimator and publication cadence in sync."""
    if hz not in (10, 15, 20, 30):
        raise ValueError('unsupported B0 stereo test rate')
    scene = conf/'robot.scn'
    tree = ET.parse(scene)
    cameras = tree.findall(".//sensor[@type='camera']")
    if len(cameras) != 2 or {s.get('name') for s in cameras} != {'camera_left','camera_right'}:
        raise ValueError('expected the B0 stereo pair')
    for cam in cameras:
        spec = cam.find('specs')
        if (float(cam.get('rate')) != 10 or spec.get('resolution_x') != '1280'
                or spec.get('resolution_y') != '720'):
            raise ValueError('expected unmodified 720p stereo profile')
        cam.set('rate',str(hz))
    app = conf/'svin2-application.yaml'
    text = app.read_text()
    for name in ('camera_rate','publish_rate'):
        key = f'  {name}: 10\n'
        if text.count(key)!=1:
            raise ValueError('unexpected native stereo timing configuration')
        text = text.replace(key,f'  {name}: {hz}\n')
    profile = conf/'sensor-profile.json'
    manifest = json.loads(profile.read_text())
    manifest.update(camera_hz=hz, requested_publish_hz=hz)
    tree.write(scene,encoding='utf-8',xml_declaration=True)
    app.write_text(text)
    profile.write_text(json.dumps(manifest,indent=2)+'\n')
