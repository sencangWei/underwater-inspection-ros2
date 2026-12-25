from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pipe_ideal_scene import Terrain, load_scene


def test_scene_xml_uses_nearest_mesh_hit_and_keeps_optical_ray_scale(tmp_path):
    world = tmp_path/'world.scn'
    world.write_text("""<scenario>
      <static name="pipe" type="cylinder">
        <dimensions radius="0.22" height="11"/>
        <world_transform xyz="-3.55 0 2.4" rpy="1.57079632679 0 0"/>
      </static>
      <static name="background" type="box">
        <dimensions xyz="1 3 3"/><world_transform xyz="-1 0 2.4" rpy="0 0 0"/>
      </static>
      <animated name="frozen" type="box">
        <dimensions xyz="1 1 1"/><origin xyz="0 0 0" rpy="0 0 0"/>
        <trajectory><keypoint xyz="2.8 -8 2.5" rpy="0 0 0"/>
          <keypoint xyz="2.8 -8 2.5" rpy="0 0 0"/></trajectory>
      </animated>
    </scenario>""")
    scene = load_scene(world)
    assert scene.surface_names == ('pipe','background','frozen')
    origin = (-5.15,0.,2.4)
    # The faceted cylinder has a volume-corrected vertex in the ray's
    # direction. Its local axial cap is not mistaken for the front face.
    step = 2*np.pi/32
    corrected = .22*np.sqrt(step/np.sin(step))
    dirs = [[2.,0.,0.],[1.,0.,.2],[-1.,0.,0.]]
    expected = ((1.6-corrected)/2,3.65,np.inf)
    np.testing.assert_allclose(scene.first_hits(origin, dirs, 5.),expected,atol=1e-8)
    np.testing.assert_allclose(scene.first_hits(origin, dirs, 1.),[expected[0],np.inf,np.inf],atol=1e-8)
    assert len(scene.first_hits(origin, np.empty((0,3)), 1.))==0
    world.write_text(world.read_text().replace('xyz="2.8 -8 2.5"','xyz="2.9 -8 2.5"',1))
    with pytest.raises(ValueError,match='non-static animator'):
        load_scene(world)


def test_heightfield_orientation_inversion_and_two_triangles(tmp_path):
    tex = np.array([[65535,43690],[21845,0]],dtype=np.uint16)
    # Asymmetric lower and upper slopes, not a coplanar height quad.
    tex[-1,-1] = 19661
    assert cv2.imwrite(str(tmp_path/'terrain.png'),tex)
    xml = tmp_path/'world.scn'
    xml.write_text("""<scenario><static name="seafloor" type="terrain">
      <height_map filename="terrain.png"/><dimensions scalex="2" scaley="4" height="3"/>
      <world_transform xyz="10 20 6" rpy="0 0 0"/>
    </static></scenario>""")
    scene = load_scene(xml)
    origin_z = 1.
    z11 = 3.*(1.-19661/65535)
    for x,y,height in ((9.,18.,0.),(11.,18.,1.),(9.,22.,2.),(11.,22.,z11),
                       (9.5,19.,.75),(10.5,21.,.75+.5*z11),(10.,20.,1.5)):
        actual = scene.first_hits((x,y,origin_z),[[0.,0.,2.]],5.)[0]
        assert actual == pytest.approx((6.-z11+height-origin_z)/2,abs=.0001)
    assert np.isinf(scene.first_hits((8.99,18.,origin_z),[[0.,0.,2.]],5.)[0])


def brute_hit(verts, faces, origin, directions, limit):
    """Independent Möller–Trumbore search over explicit terrain triangles."""
    hits = np.full(len(directions), np.inf)
    for triangle in faces:
        a,b,c = verts[triangle]
        e1,e2 = b-a,c-a
        p = np.cross(directions,e2)
        det = p@e1
        q = np.cross(origin-a,e1)
        with np.errstate(invalid='ignore',divide='ignore'):
            u = (p@(origin-a))/det
            v = (directions@q)/det
            scale = (q@e2)/det
        accept = (abs(det)>1e-9) & (u>=-1e-9) & (v>=-1e-9) & (u+v<=1+1e-9) & (scale>1e-9) & (scale<=limit)
        hits = np.minimum(hits,np.where(accept,scale,np.inf))
    return hits


def test_terrain_cell_traversal_matches_independent_triangles_with_rotation():
    rng = np.random.default_rng(42)
    z = rng.uniform(-.7,.2,(15,11))
    sx,sy = .30,.22
    position = np.array([4.,-3.,5.])
    rotation = Rotation.from_euler('xyz',[.07,-.09,.24])
    t = Terrain('test',position,rotation.inv(),np.array([sx,sy]),z)
    y,x = np.indices(z.shape)
    local_verts = np.stack(((x-5)*sx,(y-7)*sy,z),axis=-1).reshape(-1,3)
    verts = position+rotation.apply(local_verts)
    faces = np.array([[i,i+11,i+1] if half==0 else [i+11,i+12,i+1]
                      for row in range(14) for col in range(10)
                      for i in (row*11+col,) for half in (0,1)])
    for local_origin in ((0.,0.,-1.3),(-2.4,-2.,-.2),(.5,-.6,.5),(0.,0.,.25)):
        origin = position+rotation.apply(local_origin)
        rays = rotation.apply(rng.uniform(-1.4,1.4,(1000,3)))
        limit = np.where(np.arange(len(rays))%5, 7., .125)
        expected = brute_hit(verts,faces,origin,rays,limit)
        actual = t.intersections(origin,rays,limit)
        assert np.isfinite(expected).sum()>8
        np.testing.assert_allclose(actual,expected,atol=1e-8)
