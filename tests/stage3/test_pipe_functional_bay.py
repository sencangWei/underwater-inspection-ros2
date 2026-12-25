from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pipe_functional_bay import BAY_CONTACT, BAY_KNOTS, BAY_LOOK, BAY_SECONDS, BAY_TEXTURE, install_bay
from pipe_survey_reference import reference, within_corridor


def test_bay_is_new_texture_geometry_and_contact_only(tmp_path):
    world = tmp_path / 'world.scn'
    world.write_text(
        '<scenario><looks><look name="ordinary"/></looks><include file="robot.scn">'
        '<arg name="vehicle_name" value="bluerov2"/><arg name="xyz" value="-5.15 0.0 2.5"/></include>'
        '<static name="pipeline" type="cylinder"><world_transform xyz="-3.55 0 2.40" '
        'rpy="1.57079632679 0 0"/></static><contact name="collision_pipeline">'
        '<first_body name="bluerov2/base_link"/><second_body name="pipeline"/><history points="1"/>'
        '<ros_publisher topic="/inspection/contact/pipeline"/></contact></scenario>'
    )
    old = ET.parse(world).getroot()
    install_bay(world)
    root = ET.parse(world).getroot()
    for query in ('./static[@name="pipeline"]', './contact[@name="collision_pipeline"]', './include',
                  './looks/look[@name="ordinary"]'):
        assert ET.tostring(old.find(query)) == ET.tostring(root.find(query))
    wall = root.find(f'./static[@name="{BAY_CONTACT}"]')
    dimensions = np.fromstring(wall.find('dimensions').get('xyz'), sep=' ')
    center = np.fromstring(wall.find('world_transform').get('xyz'), sep=' ')
    np.testing.assert_allclose(center + [5.15, 0.0, 0.0] - dimensions * .5, [3.55, -2.4, .8])
    assert wall.find('look').get('name') == BAY_LOOK
    assert root.find(f'./contact[@name="collision_{BAY_CONTACT}"]/ros_publisher').get('topic') == (
        f'/inspection/contact/{BAY_CONTACT}'
    )
    texture = tmp_path / BAY_TEXTURE
    assert root.find(f'./looks/look[@name="{BAY_LOOK}"]').get('texture') == str(texture)
    with Image.open(texture) as image:
        pixels = np.asarray(image)
        assert pixels.shape == (1024, 1024, 3) and pixels[:, :, 0].std() > 20
    with pytest.raises(ValueError, match='already present'):
        install_bay(world)


def test_bay_profile_never_needs_the_pipe_crossing_or_watchdog_extension():
    anchor = np.array((0.0, 0.0, 2.5, 0.0))
    assert BAY_SECONDS < 45
    for t in np.linspace(0, BAY_SECONDS, 441):
        p = reference(anchor, t, BAY_KNOTS)
        assert p[0] <= 0
        assert within_corridor(anchor, p, upstream=True)
