"""Explicit surveyed simulation fixture. Never publish it as a sensor map."""

import json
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
B1_TAG_LOOK = 'flat_demo_b1_apriltag_board'
B1_TAG_TEXTURE = 'flat-demo-b1-tag-board.png'
B1_TAG_SURVEY = 'b1-tag-board.json'
B1_TAG_PPM = 480
# Marker id, east/depth offsets from the board centre, and black square side in
# texture pixels (an integer multiple of the 6+2 AprilTag36h11 cell count).
B1_TAG_LAYOUT = (
    (0, .015, 0., 48), (1, .225, 0., 56),
    (2, -.175, .020, 48), (3, .415, .035, 48),
    (4, -.06, -.155, 40), (5, .145, -.155, 40), (6, .34, -.155, 40),
    (7, -.60, -.24, 96), (8, .62, -.24, 96),
    (9, -1.08, .26, 128), (10, 1.04, .24, 128),
    (11, -.34, .34, 96), (12, .37, .37, 96),
    (13, -1.34, -.36, 128), (14, 1.34, -.36, 128),
)


def write_b1_tag_board(base_texture, destination, spawn, center):
    import cv2
    from PIL import Image

    aruco = getattr(cv2,'aruco',None)
    if aruco is None or not hasattr(aruco,'DICT_APRILTAG_36h11'):
        raise ValueError('the opt-in B1 board requires the OpenCV ArUco AprilTag36h11 dictionary')
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    draw_marker = aruco.generateImageMarker if hasattr(aruco,'generateImageMarker') else aruco.drawMarker
    width, height = (round(size*B1_TAG_PPM) for size in BACKDROP_SIZE_M[1:])
    with Image.open(base_texture) as base:
        canvas = base.resize((width,height),getattr(Image,'Resampling',Image).BILINEAR).convert('RGB')
    n_front = float(center[0]-spawn[0]-BACKDROP_SIZE_M[0]/2)
    corners, pixel_corners, sizes = {}, {}, {}
    used = np.zeros((height,width),dtype=bool)
    for ident,east,down,side_px in B1_TAG_LAYOUT:
        assert side_px % 8 == 0
        x0 = round(width/2+east*B1_TAG_PPM)-side_px//2
        y0 = round(height/2+down*B1_TAG_PPM)-side_px//2
        x1,y1 = x0+side_px,y0+side_px
        white = side_px//4
        if (x0<white or y0<white or x1+white>width or y1+white>height
                or used[y0-white:y1+white,x0-white:x1+white].any()):
            raise ValueError('B1 optical landmark or quiet zone exceeds or overlaps the board layout')
        used[y0-white:y1+white,x0-white:x1+white] = True
        canvas.paste((255,255,255),(x0-white,y0-white,x1+white,y1+white))
        tag = Image.fromarray(draw_marker(dictionary,ident,side_px)).convert('RGB')
        canvas.paste(tag,(x0,y0))
        points = ((x0,y0),(x1,y0),(x1,y1),(x0,y1))
        key = str(ident)
        pixel_corners[key] = points
        # BuildBox uv_mode=1 negative-N face and vertical image flip in
        # LoadTexture map image +x to +E, image +y to +D. Use pixel edges at
        # the transition to the white quiet zone, not its outside boundary.
        corners[key] = [[n_front, float(center[1]-spawn[1]+(x-width/2)/B1_TAG_PPM),
                          float(center[2]+(y-height/2)/B1_TAG_PPM)] for x,y in points]
        sizes[key] = side_px/B1_TAG_PPM
    with destination.open('xb') as image:
        canvas.save(image,format='PNG')
    survey = dict(schema='b1_apriltag_board_v1',dictionary='DICT_APRILTAG_36h11',frame_id='fixture_ned',
                  world_ned_origin_m=[float(spawn[0]),float(spawn[1]),0.],
                  uv_mode=1,face_normal_ned=[-1,0,0],texture_file=destination.name,
                  texture_width_height_px=[width,height],corners_order='TL,TR,BR,BL of black square edges',
                  corners_texture_xy_px=pixel_corners,corners_ned_m=corners,marker_size_m=sizes)
    with (destination.parent/B1_TAG_SURVEY).open('x') as stream:
        json.dump(survey,stream,indent=2,allow_nan=False)
        stream.write('\n')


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


def install_known_fixture(world_path, *, textured_backdrop=False, tagged_backdrop=False):
    """Add a monitored post and optional optical contrast outside the surveyed basin."""
    if tagged_backdrop and not textured_backdrop:
        raise ValueError('B1 tag board requires the existing textured backdrop geometry')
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
        if tagged_backdrop:
            ET.SubElement(backdrop,'look',name=B1_TAG_LOOK,uv_mode='1')
        else:
            ET.SubElement(backdrop,'look',name=KNOWN_LOOK)
        backdrop_center=spawn+BACKDROP_NED_OFFSET_M
        placement=ET.SubElement(backdrop,'world_transform',xyz=' '.join(f'{v:.7f}' for v in backdrop_center),rpy='0 0 0')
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
    if tagged_backdrop:
        tag_texture = world.parent/B1_TAG_TEXTURE
        write_b1_tag_board(texture,tag_texture,spawn,backdrop_center)
        ET.SubElement(looks,'look',name=B1_TAG_LOOK,rgb='1.0 1.0 1.0',roughness='0.9',
                      texture=str(tag_texture.resolve()))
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
