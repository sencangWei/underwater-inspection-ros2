"""Isolated B0 stereo image capture with fixed body and controlled lamp direction."""

import argparse
from pathlib import Path
import os
import shutil
import signal
import sys
import subprocess
import time
from xml.etree import ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT/'.local/stage2-sample-clock/bridge-install'
ASSETS = ROOT/'install/share/stonefish_description'
sys.path.insert(0, str(ROOT/'stage1/tools'))
from render_case import load_case, render_case

SOURCE = None  # Default to the current scene. An explicit snapshot is for replay only.
TOPICS = ['/clock','/bluerov2/odometry']+[
    f'/bluerov2/stereo/{eye}/{topic}' for eye in ('left','right') for topic in ('image_color','camera_info')]
MODES = {'ambient':None,'axial':0.,'oblique':55.}


def prepare(scene_source, dest, angle, *, overview=False):
    if scene_source is None:
        render_case(dict(load_case('B0'), camera_profile='720p'), dest)
        scene_source = dest
    else:
        dest.mkdir()
    def rewrite(tree,field):
        for element in tree.iter():
            value=element.get(field,'')
            if value.startswith('/'):
                replacement=scene_source/Path(value).name
                if replacement.is_file():
                    shutil.copy2(replacement,dest/replacement.name)
                    element.set(field,str(dest/replacement.name))

    world = ET.parse(scene_source/'world.scn')
    robot = ET.parse(scene_source/'robot.scn')
    if scene_source != dest:
        for tree in (world,robot):
            for field in ('file','filename','texture','normal_map'):
                rewrite(tree,field)
    r = robot.find('robot')
    r.set('fixed','true')
    for msis in r.findall("./sensor[@type='msis']"):
        r.remove(msis)
    include = next(t for t in world.findall('include') if t.find("./arg[@name='vehicle_name']") is not None)
    include.find("./arg[@name='xyz']").set('value','2.6 -2.5 1.5' if overview else '.85 0 2.5')
    include.find("./arg[@name='rpy']").set('value','0 0 2.24' if overview else '0 0 3.141592653589793')
    for glue in world.findall("./glue[@name='stage2_comparison_support']"):
        world.getroot().remove(glue)
    if angle is not None:
        # As in the vendored Stonefish ScenarioParser, world lamps point
        # along local +Z. Use one lamp, equal radius and target distance.
        t = np.deg2rad(angle)
        center = np.fromstring(world.find("./static[@name='pillar_main']/world_transform").get('xyz'),sep=' ')
        aim = np.r_[center[:2],2.5]
        pos = aim+np.array([2.*np.cos(t),2.*np.sin(t),-.12])
        d = aim-pos
        yaw = np.arctan2(d[1],d[0])
        pitch = np.arctan2(np.linalg.norm(d[:2]),d[2])
        lamp = ET.SubElement(world.getroot(),'light',name='lighting_control_lamp')
        ET.SubElement(lamp,'specs',illuminance='1800',radius='.05',cone_angle='65')
        ET.SubElement(lamp,'color',rgb='1 1 1')
        ET.SubElement(lamp,'world_transform',xyz=' '.join(map(str,pos)),
                      rpy=f'0 {pitch} {yaw}')
    for tree,file in ((world,'world.scn'),(robot,'robot.scn')):
        tree.write(dest/file,encoding='utf-8',xml_declaration=True)


def stop(p):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid,signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        p.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid,signal.SIGTERM)
        p.wait(timeout=4)


def capture(source, dest, mode, domain, *, overview=False):
    env={**os.environ,'ROS_DOMAIN_ID':str(domain),'ROS_LOCALHOST_ONLY':'1',
         'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp',
         'FASTRTPS_DEFAULT_PROFILES_FILE':str(ROOT/'stage1/config/fastdds.xml'),
         'STAGE2_SAMPLE_CLOCK':'1','STAGE1_CAMERA_READBACK':'rgba',
         'STAGE1_CAPTURE_ONLY':'1','STAGE1_STEREO_ASYNC_READBACK':'1'}
    dest.mkdir()
    prepare(source,dest/'config_snapshot',MODES[mode],overview=overview)
    recorder=sim=None
    with (dest/'run.log').open('x') as log:
        try:
            recorder=subprocess.Popen(['ros2','bag','record','--storage','sqlite3','-o',str(dest/'raw'),*TOPICS],
                                      env=env,stdout=log,stderr=log,start_new_session=True)
            time.sleep(1.4)
            sim=subprocess.Popen([str(BRIDGE/'lib/stonefish_ros2/stonefish_simulator'),str(ASSETS),
                                  str(dest/'config_snapshot/world.scn'),'100.0','640','480','low',
                                  '--ros-args','-r','__ns:=/stage1_sim','-p','use_sim_time:=true'],
                                  env=env,stdout=log,stderr=log,start_new_session=True)
            try:
                sim.wait(timeout=11.)
                raise RuntimeError(f'Stonefish exited before capture deadline: {sim.returncode}')
            except subprocess.TimeoutExpired:
                pass
        finally:
            stop(sim)
            stop(recorder)
    metadata=dest/'raw/metadata.yaml'
    if not metadata.is_file():
        raise RuntimeError('capture did not seal a recording')
    topics=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']['topics_with_message_count']
    counts={t['topic_metadata']['name']:t['message_count'] for t in topics}
    if min((counts.get(name,0) for name in TOPICS),default=0)<10:
        raise RuntimeError('capture has no usable native stereo/time/pose stream, see run.log')


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('mode',choices=MODES)
    p.add_argument('--domain',type=int,required=True)
    p.add_argument('--source',type=Path,default=SOURCE)
    p.add_argument('--overview',action='store_true',help='frame both piers in one stereo pair')
    a=p.parse_args()
    capture(a.source.resolve() if a.source else None,a.output.resolve(),a.mode,a.domain,overview=a.overview)
