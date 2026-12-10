"""Explicit, surveyed B0 simulation fixture. Never publish it as a sensor map."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from pipe_functional_bay import write_texture


KNOWN_CONTACT = 'flat_demo_post'
KNOWN_BACKDROP_CONTACT = 'flat_demo_backdrop'
KNOWN_LOOK = 'flat_demo_post_texture'
KNOWN_TEXTURE = 'flat-demo-post.png'
KNOWN_GOAL_NE = (2.33, .12)
POST_NE = (1.4, 0.)
POST_RADIUS_M = .19
POST_HEIGHT_M = 4.6
POST_CENTER_DEPTH_OFFSET_M = .95
BASIN_LO = (-.90, -1.55, -.75)
BASIN_HI = (3.00, 1.55, .75)
BACKDROP_NED_OFFSET_M = (3.06, 0., 0.)
BACKDROP_SIZE_M = (.06, 4.2, 2.7)


def _vec(node, name):
    try:
        values = np.asarray(tuple(map(float, node.attrib[name].split())))
    except (AttributeError, KeyError, ValueError) as exc:
        raise ValueError(f'expected finite scene vector {name}') from exc
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError(f'expected finite scene vector {name}')
    return values


def _positive(node, name):
    try:
        value = float(node.attrib[name])
    except (AttributeError, KeyError, ValueError) as exc:
        raise ValueError(f'expected positive scene dimension {name}') from exc
    if not math.isfinite(value) or value <= 0.:
        raise ValueError(f'expected positive scene dimension {name}')
    return value


def _world_bounds(item, pose):
    center, rpy = _vec(pose,'xyz'), _vec(pose,'rpy')
    dim = item.find('dimensions')
    shape = item.get('type')
    rotation = Rotation.from_euler('xyz',rpy).as_matrix()
    if shape == 'box':
        size = _vec(dim,'xyz')
        if np.any(size <= 0.):
            raise ValueError('invalid box dimensions')
        reach = np.abs(rotation) @ (size*.5)
    elif shape == 'cylinder':
        axis = np.abs(rotation[:,2])
        reach = (_positive(dim,'radius')*np.sqrt(np.maximum(0.,1.-axis**2))
                 + .5*_positive(dim,'height')*axis)
    elif shape == 'terrain' and np.all(np.abs(rpy) < 1e-9):
        reach = np.array([np.inf,np.inf,_positive(dim,'height')])
    else:
        raise ValueError(f'unvalidated known fixture shape {shape!r}')
    return center-reach,center+reach


def _intersects(a_lo,a_hi,b_lo,b_hi):
    return np.all(a_hi >= b_lo) and np.all(a_lo <= b_hi)


def _reject_intersection(item, pose, basin_lo, basin_hi):
    if _intersects(*_world_bounds(item,pose),basin_lo,basin_hi):
        raise ValueError(f'original scene object intrudes into the declared basin: {item.get("name")}')


def _append_contact(root, template, object_name):
    contact=ET.fromstring(ET.tostring(template))
    contact.set('name',f'collision_{object_name}')
    contact.find('second_body').set('name',object_name)
    contact.find('ros_publisher').set('topic',f'/inspection/contact/{object_name}')
    root.append(contact)


def install_known_fixture(world_path, *, textured_backdrop=False):
    """Add a contact-monitored post and optionally add texture outside the surveyed basin."""
    world = Path(world_path)
    tree = ET.parse(world)
    root = tree.getroot()
    looks = root.find('looks')
    template = root.find("./contact[@name='collision_pillar_main']")
    if root.tag != 'scenario' or looks is None or template is None:
        raise ValueError('expected rendered B0 with a pillar contact template')
    if (root.find(f"./static[@name='{KNOWN_CONTACT}']") is not None
            or root.find(f"./static[@name='{KNOWN_BACKDROP_CONTACT}']") is not None
            or looks.find(f"./look[@name='{KNOWN_LOOK}']") is not None):
        raise ValueError('known B0 fixture already present')
    if (template.find('first_body') is None or template.find('first_body').get('name')!='bluerov2/base_link'
            or template.find('second_body') is None or template.find('ros_publisher') is None):
        raise ValueError('invalid B0 contact template')

    robot = None
    for include in root.findall('include'):
        if include.get('file') == 'data/worlds/common/visual.scn':
            continue
        if (robot is not None or Path(include.get('file','')).name != 'robot.scn'
                or include.find("./arg[@name='vehicle_name'][@value='bluerov2']") is None):
            raise ValueError('unexpected included geometry in known fixture world')
        robot=include
    if robot is None:
        raise ValueError('expected the rendered BlueROV2 include')
    spawn = _vec(robot.find("./arg[@name='xyz']"),'value')
    orientation = _vec(robot.find("./arg[@name='rpy']"),'value')
    if not np.allclose(orientation,0.,atol=1e-9,rtol=0.):
        raise ValueError('known fixture basin expects a north-aligned rendered spawn')
    lo,hi = spawn+BASIN_LO,spawn+BASIN_HI
    if any(root.findall(tag) for tag in ('dynamic','floating','vehicle')):
        raise ValueError('unexpected moving geometry in known fixture world')
    anchors = root.findall('robot')
    if len(anchors)>1:
        raise ValueError('unexpected additional robot in known fixture world')
    for support in anchors:
        link = support.find('base_link')
        if (support.attrib!={'name':'fixture_anchor','fixed':'true','self_collisions':'false'}
                or sorted(item.tag for item in support)!=['base_link','world_transform']
                or link.get('name')!='base_link' or link.get('type')!='box'
                or not np.allclose(_vec(link.find('origin'),'xyz'),0.,atol=1e-9,rtol=0.)
                or not np.allclose(_vec(link.find('origin'),'rpy'),0.,atol=1e-9,rtol=0.)):
            raise ValueError('unexpected robot geometry in known fixture world')
        _reject_intersection(link,support.find('world_transform'),lo,hi)
    for obj in root.findall('static'):
        _reject_intersection(obj,obj.find('world_transform'),lo,hi)
    for obj in root.findall('animated'):
        # The rendered B0 placeholder is a colliding, but parked, animation.
        points = obj.findall('./trajectory/keypoint')
        origin=obj.find('origin')
        if (not points or not np.allclose(_vec(origin,'xyz'),0.,atol=1e-9,rtol=0.)
                or not np.allclose(_vec(origin,'rpy'),0.,atol=1e-9,rtol=0.)
                or any(_vec(p,'xyz').tolist()!=_vec(points[0],'xyz').tolist()
                       or _vec(p,'rpy').tolist()!=_vec(points[0],'rpy').tolist()
                       for p in points[1:])):
            raise ValueError('known fixture only accepts the parked B0 animation')
        _reject_intersection(obj,points[0],lo,hi)

    backdrop=None
    if textured_backdrop:
        backdrop=ET.Element('static',name=KNOWN_BACKDROP_CONTACT,type='box')
        ET.SubElement(backdrop,'dimensions',xyz=' '.join(map(str,BACKDROP_SIZE_M)))
        ET.SubElement(backdrop,'material',name='Concrete')
        ET.SubElement(backdrop,'look',name=KNOWN_LOOK)
        xyz=spawn+BACKDROP_NED_OFFSET_M
        placement=ET.SubElement(backdrop,'world_transform',xyz=' '.join(f'{v:.7f}' for v in xyz),rpy='0 0 0')
        backdrop_lo,backdrop_hi=_world_bounds(backdrop,placement)
        if not backdrop_lo[0]>hi[0]+1e-6:
            raise ValueError('texture backdrop must lie strictly behind the declared basin')
        for existing in root.findall('static'):
            if _intersects(*_world_bounds(existing,existing.find('world_transform')),backdrop_lo,backdrop_hi):
                raise ValueError(f'known texture backdrop overlaps original scene object: {existing.get("name")}')

    texture=world.parent/KNOWN_TEXTURE
    write_texture(texture)
    ET.SubElement(looks,'look',name=KNOWN_LOOK,rgb='1.0 1.0 1.0',roughness='0.9',
                  texture=str(texture.resolve()))
    post=ET.SubElement(root,'static',name=KNOWN_CONTACT,type='cylinder')
    ET.SubElement(post,'dimensions',radius=str(POST_RADIUS_M),height=str(POST_HEIGHT_M))
    ET.SubElement(post,'material',name='Concrete')
    ET.SubElement(post,'look',name=KNOWN_LOOK)
    xyz=spawn+(*POST_NE,POST_CENTER_DEPTH_OFFSET_M)
    ET.SubElement(post,'world_transform',xyz=' '.join(f'{v:.7f}' for v in xyz),rpy='0 0 0')
    _append_contact(root,template,KNOWN_CONTACT)
    if backdrop is not None:
        root.append(backdrop)
        _append_contact(root,template,KNOWN_BACKDROP_CONTACT)
    tree.write(world,encoding='utf-8',xml_declaration=True)


def known_volume(resolution, anchor_map_ne, anchor_map_yaw, depth_map):
    """Rasterize the named surveyed basin and post in map NED, with unknown outside."""
    from volume_planner import FREE, OCCUPIED, UNKNOWN, Volume

    anchor=np.asarray(anchor_map_ne,dtype=float)
    if (anchor.shape!=(2,) or not np.isfinite(anchor).all() or not math.isfinite(depth_map)
            or not math.isfinite(anchor_map_yaw) or not .025<=resolution<=.25):
        raise ValueError('invalid known facility origin, orientation, depth or grid spacing')
    c,s=math.cos(anchor_map_yaw),math.sin(anchor_map_yaw)
    rotation=np.array(((c,-s),(s,c)))
    corners=np.array([[n,e] for n in (BASIN_LO[0],BASIN_HI[0]) for e in (BASIN_LO[1],BASIN_HI[1])])
    xy_corners=corners@rotation.T+anchor
    low=np.r_[xy_corners.min(axis=0),depth_map+BASIN_LO[2]]
    high=np.r_[xy_corners.max(axis=0),depth_map+BASIN_HI[2]]
    # Include an explicit ring of UNKNOWN even in axis-aligned cases.
    origin=np.floor(low/resolution)*resolution-resolution
    shape=np.ceil((high-origin)/resolution).astype(int)+1
    ne=np.stack(np.meshgrid(*(origin[i]+(np.arange(shape[i])+.5)*resolution
                              for i in (0,1)),indexing='ij'),axis=-1)
    local=(ne-anchor)@rotation
    xy_reach=.5*resolution*np.abs(rotation).sum(axis=0)
    free_xy=np.all((local-xy_reach>=np.asarray(BASIN_LO[:2])-1e-10)
                   & (local+xy_reach<=np.asarray(BASIN_HI[:2])+1e-10),axis=-1)
    z=origin[2]+(np.arange(shape[2])+.5)*resolution
    free_z=(z-.5*resolution>=low[2]-1e-10)&(z+.5*resolution<=high[2]+1e-10)
    grid=np.full(shape,UNKNOWN,dtype=np.int8)
    grid[free_xy[:,:,None]&free_z]=FREE
    post_ne=rotation@POST_NE+anchor
    # Distance from the circular post axis to the closest corner/edge/interior
    # of each square cell. Touching a physical surface never becomes FREE.
    planar_distance=np.linalg.norm(np.maximum(np.abs(ne-post_ne)-.5*resolution,0.),axis=-1)
    for_post=(planar_distance<=POST_RADIUS_M+1e-10)[:,:,None]&free_z
    grid[for_post]=OCCUPIED
    return Volume(grid,origin,resolution,'local_ned')
