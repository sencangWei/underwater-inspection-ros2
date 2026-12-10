import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from known_pipe_tracking_pilot import GUARD_DATUM_MARGIN_M, MAX_SPEED_MPS, certified, reference
from run_known_pipe_tracking import CONTACTS, SCENE, SPAWN, build_plan, install_fixture


def test_plan_has_three_dimensional_passage_with_tracking_reserve():
    scene=json.loads(SCENE.read_text())
    plan=build_plan(scene)
    cases=plan['planner']['cases']
    assert cases['fixed_depth']['status']==cases['blocked_underpass']['status']=='no_route'
    assert scene['margin_m']==pytest.approx(.15)
    assert cases['underpass']['min_obstacle_clearance_m']>scene['margin_m']+plan['tracking_reserve_m']
    path=plan['planned_path_ned_m']
    stamps=plan['target_time_s']
    assert np.allclose(np.asarray(path[0])+plan['world_offset_ned_m'],SPAWN)
    refs=[reference(path,stamps,t) for t in np.linspace(0.,stamps[-1],301)]
    assert np.allclose(refs[-1],scene['goal_ned_m'])
    assert all(certified(scene,a,b,GUARD_DATUM_MARGIN_M) for a,b in zip(refs,refs[1:]))
    assert np.linalg.norm(np.diff(refs,axis=0),axis=1).max()<=MAX_SPEED_MPS*stamps[-1]/300.
    assert not certified(scene,scene['start_ned_m'],scene['goal_ned_m'])


def test_only_matching_pipe_and_safe_deeper_terrain_remain(tmp_path):
    plan=build_plan(json.loads(SCENE.read_text()))
    world=tmp_path/'world.scn'
    world.write_text('''<scenario>
        <static name="seafloor" type="terrain"><dimensions height="1.2"/>
            <world_transform xyz="0 0 6.2"/></static>
        <static name="pipeline" type="cylinder"><dimensions radius=".22" height="11"/>
            <world_transform xyz="0 3.6 5.3" rpy="0 1.57 0"/></static>
        <static name="conflicting"/><animated name="conflicting"/>
        <include file="robot.scn"><arg name="vehicle_name" value="bluerov2"/>
            <arg name="xyz" value="-5.15 0 2.5"/></include>
        <contact name="collision_seafloor"><first_body name="bluerov2/base_link"/>
            <second_body name="seafloor"/><ros_publisher topic="/inspection/contact/seafloor"/></contact>
        <contact name="other"/><glue name="stage2_comparison_support"/>
        </scenario>''')
    install_fixture(world,plan)
    tree=ET.parse(world)
    static=tree.findall('static')
    assert [node.get('name') for node in static]==['seafloor','p01_pipe']
    assert not tree.findall('animated')
    assert float(static[0].find('world_transform').get('xyz').split()[2])-1.2 >4.25
    assert static[1].find('dimensions').attrib=={'radius':'0.32','height':'3.2'}
    pose=static[1].find('world_transform').attrib
    assert pose=={'xyz':'-1.15 0 2.5','rpy':'1.57079632679 0 0'}
    assert tuple(node.get('topic') for node in tree.findall('contact/ros_publisher'))==CONTACTS
    assert tree.find('glue') is not None
