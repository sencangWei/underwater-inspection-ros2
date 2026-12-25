import json
from pathlib import Path
from string import Template
import sys
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image
import pytest


ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'stage3'),str(ROOT/'stage4')]
from flat_known_fixture import (B1_TAG_LOOK,B1_TAG_SURVEY,B1_TAG_TEXTURE,BASIN_HI,
                                KNOWN_BACKDROP_CONTACT,KNOWN_CONTACT,KNOWN_GOAL_NE,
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
    assert not (tmp_path/B1_TAG_SURVEY).exists()


def test_b1_tagged_board_preserves_geometry_and_has_calibrated_detectable_corners(tmp_path):
    cv2=pytest.importorskip('cv2')
    if not hasattr(cv2,'aruco'):
        pytest.skip('OpenCV AprilTag detector required for this optional fixture')
    old_dir=tmp_path/'original'
    new_dir=tmp_path/'b1'
    old_dir.mkdir()
    new_dir.mkdir()
    old_world=render(old_dir,PARKED+SUPPORT)
    world=render(new_dir,PARKED+SUPPORT)
    install_known_fixture(old_world,textured_backdrop=True)
    install_known_fixture(world,textured_backdrop=True,tagged_backdrop=True)
    old,new=[ET.parse(w).getroot() for w in (old_world,world)]
    assert ET.tostring(old.find(f"static[@name='{KNOWN_CONTACT}']"))==ET.tostring(
        new.find(f"static[@name='{KNOWN_CONTACT}']"))
    board = new.find(f"static[@name='{KNOWN_BACKDROP_CONTACT}']")
    old_board = old.find(f"static[@name='{KNOWN_BACKDROP_CONTACT}']")
    assert board.find('look').attrib == {'name':B1_TAG_LOOK,'uv_mode':'1'}
    assert new.find(f"looks/look[@name='{B1_TAG_LOOK}']").get('texture')==str(new_dir/B1_TAG_TEXTURE)
    board.find('look').attrib = old_board.find('look').attrib
    assert ET.tostring(board)==ET.tostring(old_board)
    assert ET.tostring(new.find(f"contact[@name='collision_{KNOWN_BACKDROP_CONTACT}']"))==ET.tostring(
        old.find(f"contact[@name='collision_{KNOWN_BACKDROP_CONTACT}']"))
    assert (old_dir/KNOWN_TEXTURE).read_bytes()==(new_dir/KNOWN_TEXTURE).read_bytes()

    survey=json.loads((new_dir/B1_TAG_SURVEY).read_text())
    assert survey['world_ned_origin_m']==[-5.15,0.,0.] and survey['uv_mode']==1
    assert survey['face_normal_ned']==[-1,0,0] and survey['frame_id']=='fixture_ned'
    texture=cv2.imread(str(new_dir/B1_TAG_TEXTURE),cv2.IMREAD_GRAYSCALE)
    assert tuple(texture.shape[::-1])==tuple(survey['texture_width_height_px'])
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco,'ArucoDetector'):
        found,ids,_=cv2.aruco.ArucoDetector(dictionary).detectMarkers(texture)
    else:
        found,ids,_=cv2.aruco.detectMarkers(texture,dictionary)
    assert sorted(ids.ravel())==list(range(15))
    for c,ident in zip(found,ids.ravel()):
        key=str(ident)
        pixels=np.asarray(survey['corners_texture_xy_px'][key])
        np.testing.assert_allclose(c.reshape(4,2),pixels,atol=1.)
        n,e,d=np.asarray(survey['corners_ned_m'][key]).T
        s=survey['marker_size_m'][key]
        np.testing.assert_allclose(n,3.03)
        np.testing.assert_allclose(e[[1,2]]-e[[0,3]],s)
        np.testing.assert_allclose(d[[2,3]]-d[[1,0]],s)

    def visible_at(rig):
        eye_results = []
        for eye in (-.06,.06):
            origin = np.asarray(rig)+(.30,eye,0.)
            visible = set()
            for key,array in survey['corners_ned_m'].items():
                delta = np.asarray(array)-origin
                p = delta[:,1:]*834.0642386183716/delta[:,0,None]
                if not np.all(np.abs(p)<[620,340]):
                    continue
                # An entire ID has to clear the upright post, not just its centre.
                if origin[0]<POST_NE[0]:
                    u = delta[:,:2]/np.linalg.norm(delta[:,:2],axis=1,keepdims=True)
                    separation = abs(u[:,0]*(POST_NE[1]-origin[1])-u[:,1]*(POST_NE[0]-origin[0]))
                    if np.any(separation<=POST_RADIUS_M):
                        continue
                visible.add(key)
            eye_results.append(visible)
        return set.intersection(*eye_results)

    assert {'9','10','13','14'}<=visible_at((0.,0.,2.5))
    assert {'0','1'}<=visible_at((*KNOWN_GOAL_NE,2.5))


def test_tagged_board_requires_opted_in_backdrop_geometry(tmp_path):
    world=render(tmp_path)
    with pytest.raises(ValueError,match='existing textured backdrop geometry'):
        install_known_fixture(world,tagged_backdrop=True)
    assert not (tmp_path/B1_TAG_SURVEY).exists()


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
