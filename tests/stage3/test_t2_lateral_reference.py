from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_lateral_capture import set_spawn_yaw
from t2_lateral_reference import SPAWN_YAW_DEG, TASK_SECONDS, reference, within_corridor


def test_reference_has_no_body_forward_motion_and_stays_inside_guarded_corridor():
    heading = np.radians(SPAWN_YAW_DEG)
    anchor = np.array([1., -2., 2.5, heading])
    forward = np.array([np.cos(heading), np.sin(heading)])
    right = np.array([-forward[1], forward[0]])
    for stamp in np.linspace(0., TASK_SECONDS, 75):
        r = reference(anchor, stamp)
        assert abs((r[:2]-anchor[:2])@forward) < 1e-12
        assert -1e-12 <= (r[:2]-anchor[:2])@right <= .35+1e-12
        np.testing.assert_allclose(r[2:], anchor[2:])
        assert within_corridor(anchor, r)


def test_snapshot_changes_only_the_rov_yaw(tmp_path):
    scene = tmp_path/'world.scn'
    scene.write_text(f'<scenario><include file="{tmp_path}/robot.scn">'
                     '<arg name="vehicle_name" value="bluerov2"/>'
                     '<arg name="xyz" value="-5.15 0 2.5"/>'
                     '<arg name="rpy" value="0 0 0"/></include></scenario>')
    before = ET.tostring(ET.parse(scene).getroot())
    set_spawn_yaw(scene, tmp_path)
    after = ET.parse(scene).getroot()
    rpy = after.find("./include/arg[@name='rpy']")
    assert np.isclose(float(rpy.get('value').split()[2]), np.radians(SPAWN_YAW_DEG))
    rpy.set('value', '0 0 0')
    assert ET.tostring(after) == before


def test_recenter_changes_yaw_only_and_keeps_slow_turn():
    anchor = np.array([0., 0., 2.5, .3])
    elapsed = np.linspace(0., TASK_SECONDS, 1001)
    old = np.array([reference(anchor, t) for t in elapsed])
    recentred = np.array([reference(anchor, t, recenter=True) for t in elapsed])
    np.testing.assert_allclose(old[:, :3], recentred[:, :3])
    degrees = np.degrees(recentred[:, 3] - anchor[3])
    assert np.isclose(degrees[0], 0.) and np.isclose(degrees[-1], -15.)
    assert np.max(np.abs(np.diff(degrees)/np.diff(elapsed))) < 2.8
