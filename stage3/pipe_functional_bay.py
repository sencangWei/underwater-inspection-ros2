"""Isolated optical test bay; the added object is seen by sensors, not copied into the map."""

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image


BAY_CONTACT = 'pipe_bay_backdrop'
BAY_LOOK = 'pipe_bay_grit'
BAY_TEXTURE = 'pipe-bay-grit.png'
BAY_WALL_FRONT = 3.55  # Local north measured from the archived BlueROV2 spawn.
BAY_WALL_THICKNESS = .14
BAY_KNOTS = np.array((
    (0., 0., 0., 0., 0.),
    (9., -.60, -.45, .10, .22),
    (12., -.60, -.45, .10, .22),
    (20., -.60, .47, .25, -.16),
    (23., -.60, .47, .25, -.16),
    (32., -.65, .45, .85, -.17),
    (35., -.65, .45, .85, -.17),
    (44., -.60, -.43, .78, .21),
))
BAY_SECONDS = float(BAY_KNOTS[-1, 0])
# First map the corridor from the original upstream viewing stations, then
# approach its observed start before handing off to the read-only query.
BAY_OBSERVED_START_KNOTS = np.vstack((BAY_KNOTS, (
    (62., .69, -.15, .75, .03),
    (67., .69, -.15, .75, .03),
)))
BAY_OBSERVED_START_SECONDS = float(BAY_OBSERVED_START_KNOTS[-1, 0])

# Keep the original entrance target so the existing brake and handoff still
# apply. Before reaching it, raytrace from two displaced upstream looks
# aimed into the entrance/first descent. No waypoint crosses the pipe.
BAY_ENTRY_COVERAGE_KNOTS = np.vstack((BAY_KNOTS, (
    (58., .03, -.40, .55, .39),
    (62., .03, -.40, .55, .39),
    (72., .28, .18, .76, -.32),
    (76., .28, .18, .76, -.32),
    (84., .62, -.13, .82, .13),
    (90., *BAY_OBSERVED_START_KNOTS[-1, 1:]),
    (93., *BAY_OBSERVED_START_KNOTS[-1, 1:]),
)))
BAY_ENTRY_COVERAGE_SECONDS = float(BAY_ENTRY_COVERAGE_KNOTS[-1, 0])


def write_texture(path):
    """A seeded, nonperiodic physical texture with detail at several stereo scales."""
    rng = np.random.default_rng(173)
    texture = np.zeros((1024, 1024), dtype=np.float32)
    for blocks, weight in ((16, .26), (36, .34), (74, .26), (152, .14)):
        tile = Image.fromarray(rng.integers(0, 256, (blocks, blocks), dtype=np.uint8))
        texture += weight * np.asarray(tile.resize((1024, 1024), getattr(Image, 'Resampling', Image).BILINEAR),
                                       dtype=np.float32)
    lum = np.clip(2.2 * (texture - 128) + 149, 35, 246)
    rgb = np.uint8(np.stack((lum, lum * .96, lum * .87), axis=-1))
    with path.open('xb') as file:
        Image.fromarray(rgb).save(file, format='PNG')


def install_bay(world: Path):
    """Append a stationary concrete backdrop and contact monitor after pipe installation."""
    world = Path(world)
    tree = ET.parse(world)
    root = tree.getroot()
    pipe = root.find("./static[@name='pipeline'][@type='cylinder']")
    template = root.find("./contact[@name='collision_pipeline']")
    for include in root.findall('include'):
        if include.find("./arg[@name='vehicle_name'][@value='bluerov2']") is not None:
            spawn = include.find("./arg[@name='xyz']")
            break
    else:
        spawn = None
    looks = root.find('looks')
    if pipe is None or template is None or spawn is None or looks is None:
        raise ValueError('expected B0 robot, cross-pipe fixture, and looks block')
    if root.find(f"./static[@name='{BAY_CONTACT}']") is not None or looks.find(f"./look[@name='{BAY_LOOK}']") is not None:
        raise ValueError('bay backdrop already present')
    texture = world.parent / BAY_TEXTURE
    write_texture(texture)
    ET.SubElement(looks, 'look', name=BAY_LOOK, rgb='1.0 1.0 1.0', roughness='0.9',
                  texture=str(texture.resolve()))
    spawn_x, spawn_y, _ = map(float, spawn.get('value').split())
    wall = ET.SubElement(root, 'static', name=BAY_CONTACT, type='box')
    ET.SubElement(wall, 'dimensions', xyz=f'{BAY_WALL_THICKNESS:g} 4.8 4.7')
    ET.SubElement(wall, 'material', name='Concrete')
    ET.SubElement(wall, 'look', name=BAY_LOOK)
    ET.SubElement(wall, 'world_transform',
                  xyz=f'{spawn_x + BAY_WALL_FRONT + BAY_WALL_THICKNESS / 2:.4f} {spawn_y:.4f} 3.15',
                  rpy='0.0 0.0 0.0')
    contact = ET.fromstring(ET.tostring(template))
    contact.set('name', f'collision_{BAY_CONTACT}')
    contact.find('second_body').set('name', BAY_CONTACT)
    contact.find('ros_publisher').set('topic', f'/inspection/contact/{BAY_CONTACT}')
    root.append(contact)
    tree.write(world, encoding='utf-8', xml_declaration=True)
