from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from run_stationary_pillar_lighting import SOURCE, prepare


def test_lighting_comparison_changes_only_lamp_transform(tmp_path):
    worlds=[]
    mounts=[]
    for angle,desc in ((0.,'head'),(55.,'side')):
        out=tmp_path/desc
        prepare(SOURCE,out,angle)
        tree=ET.parse(out/'world.scn').getroot()
        lamp=tree.find("./light[@name='lighting_control_lamp']")
        tf=lamp.find('world_transform')
        xyz=np.fromstring(tf.get('xyz'),sep=' ')
        rot=Rotation.from_euler('xyz',np.fromstring(tf.get('rpy'),sep=' '))
        target=np.array([-1.3,0.,2.5])-xyz
        assert np.allclose(rot.apply([0.,0.,1.]),target/np.linalg.norm(target))
        mounts.append(np.linalg.norm(target))
        lamp.remove(tf)
        worlds.append(ET.tostring(tree).replace(str(out).encode(),b'SNAPSHOT'))
        assert ET.parse(out/'robot.scn').find('robot').get('fixed')=='true'
    assert worlds[0]==worlds[1]
    assert np.isclose(mounts[0],mounts[1])


def test_both_piers_keep_distinct_local_materials_on_snapshot_copy(tmp_path):
    from PIL import Image

    original = tmp_path/'current'
    prepare(None, original, None, overview=True)
    copy = tmp_path/'copy'
    prepare(original, copy, None, overview=True)
    for folder in (original, copy):
        scene = ET.parse(folder/'world.scn')
        assets = set()
        for name, expected, radius in [('pillar_main', 'pier_aged', '0.75'),
                                        ('pillar_side', 'pier_concrete', '0.55')]:
            pier = scene.find(f"./static[@name='{name}']")
            assert pier.find('dimensions').attrib == dict(radius=radius, height='5.2')
            assert pier.find('look').get('name') == expected
            material = scene.find(f"./looks/look[@name='{expected}']")
            for field in ('texture', 'normal_map'):
                path = Path(material.get(field))
                assert path.parent == folder
                with Image.open(path) as texture:
                    assert texture.size == (2048, 2048)
                    texture.verify()
                assets.add(path)
        assert len(assets) == 4
