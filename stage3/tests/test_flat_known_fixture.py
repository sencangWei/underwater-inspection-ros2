from pathlib import Path
from string import Template
import sys
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image
import pytest


ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'stage3'),str(ROOT/'stage4')]
from flat_known_fixture import (BASIN_HI,KNOWN_BACKDROP_CONTACT,KNOWN_CONTACT,KNOWN_GOAL_NE,
                                KNOWN_LOOK,KNOWN_TEXTURE,POST_NE,POST_RADIUS_M,
                                install_known_fixture,known_volume)
from pipe_underpass import grid_astar
from volume_planner import FREE,OCCUPIED,UNKNOWN,FixedDepthSpace


PARKED = '''
<animated name="moving_obstacle" type="box" collisions="true">
  <dimensions xyz="0.5 0.5 0.7"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <trajectory type="pwl" playback="onetime">
    <keypoint time="0" xyz="2.8 -8 2.5" rpy="0 0 0"/>
    <keypoint time="20" xyz="2.8 -8 2.5" rpy="0 0 0"/>
  </trajectory>
</animated>'''

SUPPORT = '''
<robot name="fixture_anchor" fixed="true" self_collisions="false">
  <base_link name="base_link" type="box" physics="submerged">
    <dimensions xyz="0.1 0.1 0.1"/><origin xyz="0 0 0" rpy="0 0 0"/>
  </base_link><world_transform xyz="-8 0 3" rpy="0 0 0"/>
</robot>'''


def render(tmp_path,obstacle=PARKED):
    world=tmp_path/'world.scn'
    src=Template((ROOT/'stage1/scenes/world.scn.in').read_text())
    world.write_text(src.substitute(jerlov='.1',current_x='0',current_y='0',current_z='0',
                        scene_dir=tmp_path,obstacle_xml=obstacle,usbl_scene_xml='',
                        spawn_x='-5.15',spawn_y='0.0',spawn_z='2.50'))
    return world


def test_known_post_uses_rendered_spawn_and_its_own_contact(tmp_path):
    world=render(tmp_path,PARKED+SUPPORT)
    old=ET.parse(world).getroot()
    install_known_fixture(world)
    root=ET.parse(world).getroot()
    for obj in old.findall('static'):
        assert ET.tostring(obj)==ET.tostring(root.find(f"./static[@name='{obj.get('name')}']"))
    post=root.find(f"./static[@name='{KNOWN_CONTACT}']")
    assert post.get('type')=='cylinder'
    assert root.find(f"./static[@name='{KNOWN_BACKDROP_CONTACT}']") is None
    assert float(post.find('dimensions').get('radius'))==POST_RADIUS_M
    center=np.fromstring(post.find('world_transform').get('xyz'),sep=' ')
    np.testing.assert_allclose(center,(-3.75,0.,3.45))
    assert post.find('material').get('name')=='Concrete'
    assert post.find('look').get('name')==KNOWN_LOOK
    monitor=root.find(f"./contact[@name='collision_{KNOWN_CONTACT}']")
    assert monitor.find('first_body').get('name')=='bluerov2/base_link'
    assert monitor.find('second_body').get('name')==KNOWN_CONTACT
    assert monitor.find('ros_publisher').get('topic')==f'/inspection/contact/{KNOWN_CONTACT}'
    path=tmp_path/KNOWN_TEXTURE
    assert root.find(f"./looks/look[@name='{KNOWN_LOOK}']").get('texture')==str(path)
    with Image.open(path) as image:
        assert np.asarray(image).std()>20.
    with pytest.raises(ValueError,match='already present'):
        install_known_fixture(world)


def test_rejects_object_inside_declared_empty_basin(tmp_path):
    world=render(tmp_path)
    world.write_text(world.read_text().replace('xyz="-1.3 0.0 3.3"','xyz="-2.8 0.0 3.3"'))
    with pytest.raises(ValueError,match='intrudes.+pillar_main'):
        install_known_fixture(world)
    assert not (tmp_path/KNOWN_TEXTURE).exists()


def test_optical_backdrop_is_textured_and_physically_outside_the_basin(tmp_path):
    world=render(tmp_path,PARKED+SUPPORT)
    install_known_fixture(world,textured_backdrop=True)
    root=ET.parse(world)
    wall=root.find(f"./static[@name='{KNOWN_BACKDROP_CONTACT}']")
    assert wall.get('type')=='box'
    center=np.fromstring(wall.find('world_transform').get('xyz'),sep=' ')
    size=np.fromstring(wall.find('dimensions').get('xyz'),sep=' ')
    assert center[0]-size[0]/2>-5.15+BASIN_HI[0]
    pillar=root.find("./static[@name='pillar_main']")
    pillar_north=float(pillar.find('world_transform').get('xyz').split()[0])
    pillar_radius=float(pillar.find('dimensions').get('radius'))
    assert center[0]+size[0]/2<pillar_north-pillar_radius
    assert wall.find('look').get('name')==KNOWN_LOOK
    contact=root.find(f"./contact[@name='collision_{KNOWN_BACKDROP_CONTACT}']")
    assert contact.find('second_body').get('name')==KNOWN_BACKDROP_CONTACT
    assert contact.find('ros_publisher').get('topic')==f'/inspection/contact/{KNOWN_BACKDROP_CONTACT}'
    # The wall has not been smuggled into the existing known-plan geometry.
    volume=known_volume(.1,(0.,0.),0.,2.5)
    assert volume.voxels[volume.index((3.06,0.,2.5))]==UNKNOWN


def test_optical_backdrop_rejects_overlap_outside_the_known_basin(tmp_path):
    world=render(tmp_path)
    src=world.read_text().replace('xyz="-1.3 0.0 3.3"','xyz="-1.315 0.0 3.3"')
    world.write_text(src)
    with pytest.raises(ValueError,match='backdrop overlaps.+pillar_main'):
        install_known_fixture(world,textured_backdrop=True)
    assert world.read_text()==src and not (tmp_path/KNOWN_TEXTURE).exists()


def test_rejects_unchecked_animation(tmp_path):
    world=render(tmp_path,PARKED.replace('time="20" xyz="2.8 -8 2.5"','time="20" xyz="-4 0 2.5"'))
    with pytest.raises(ValueError,match='parked'):
        install_known_fixture(world)


def test_rejects_fixed_support_intruding_into_declared_basin(tmp_path):
    world=render(tmp_path,PARKED+SUPPORT.replace('xyz="-8 0 3"','xyz="-4 0 3"'))
    with pytest.raises(ValueError,match='intrudes.+base_link'):
        install_known_fixture(world)


@pytest.mark.parametrize('angle',[0.,.41,np.pi/2])
def test_prior_rotates_existing_post_and_keeps_outside_unknown(angle):
    anchor=np.array((-.24,.54))
    depth=2.58
    volume=known_volume(.10000000149,anchor,angle,depth)
    c,s=np.cos(angle),np.sin(angle)
    rotation=np.array(((c,-s),(s,c)))
    def value(ne, down=depth):
        return volume.voxels[volume.index((*(anchor+rotation@ne),down))]
    assert value(POST_NE)==OCCUPIED
    assert value((.02,0.))==FREE
    assert value(KNOWN_GOAL_NE)==FREE
    assert value((-.94,0.))==UNKNOWN
    assert value((.5,0.),depth+.81)==UNKNOWN
    assert np.all(volume.voxels[0]==UNKNOWN)


def test_known_fixture_has_a_full_detour_at_original_circular_clearance():
    volume=known_volume(.1,(0.,0.),0.,2.5)
    cells=volume.voxels[:,:,volume.index((0,0,2.5))[2]]
    space=FixedDepthSpace(volume,cells,.55)
    start=(0.,0.,2.5)
    goal=(*KNOWN_GOAL_NE,2.5)
    assert space.contains(start) and space.contains(goal)
    assert not space.edge_free(start,goal)
    fixed=2.5
    grid_start=(*volume.center(volume.index(start))[:2],fixed)
    grid_goal=(*volume.center(volume.index(goal))[:2],fixed)
    path=(start,*grid_astar(grid_start,grid_goal,.1,space.edge_free,fixed_depth=True),goal)
    assert len(path)>2
    assert max(abs(p[1]) for p in path)>.65
    assert all(space.edge_free(a,b) for a,b in zip(path,path[1:]))
