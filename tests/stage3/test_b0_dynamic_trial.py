from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_b0_dynamic_trial import CROSSING, OBSTACLE_TRUTH, ROOT, change_trajectory
from audit_b0_pipe_native import local_volume, state
from pipe_survey_reference import KNOTS, reference, within_corridor


def test_obstacle_uses_original_physics_with_record_only_pose(tmp_path):
    off = (ROOT/'stage1/scenes/obstacle_off.xml').read_text()
    world = tmp_path/'world.scn'
    world.write_text('<scenario><static name="other" />'+off+'</scenario>')
    before = ET.parse(world).getroot()
    change_trajectory(world)
    after = ET.parse(world).getroot()
    assert ET.tostring(before.find('static')) == ET.tostring(after.find('static'))
    old, new = (r.find('animated') for r in (before, after))
    assert old.attrib == new.attrib
    for tag in ('dimensions', 'origin', 'material', 'look'):
        assert ET.tostring(old.find(tag)) == ET.tostring(new.find(tag))
    assert new.find('ros_subscriber') is None
    assert new.find('ros_publisher').attrib == {'topic': OBSTACLE_TRUTH}
    assert new.find('trajectory').attrib == {'type': 'pwl', 'playback': 'onetime'}
    assert tuple(tuple(map(float, (key.get('time'), *key.get('xyz').split())))
                 for key in new.findall('trajectory/keypoint')) == CROSSING


def test_cross_pipe_reference_descends_before_advancing_beyond_staging_line():
    anchor = np.array((1., 2., 2.5, .2))
    for tick in np.linspace(KNOTS[0,0], KNOTS[-1,0], 201):
        pose = reference(anchor, tick)
        assert within_corridor(anchor, pose)
    assert not within_corridor(np.zeros(4), np.array((1.20, 0., .9, 0.)))


def test_native_pipe_volume_flip_preserves_centres_and_unknown():
    vol = local_volume(np.array(((0, 0, -21), (2, 0, -21))), np.array((False,True)), .1)
    assert np.allclose(vol.center((0,0,0)), (.05,-.05,2.05))
    assert state(vol,(.05,-.05,2.05)) == 'free'
    assert state(vol,(.15,-.05,2.05)) == 'unknown'
    assert state(vol,(.25,-.05,2.05)) == 'occupied'
