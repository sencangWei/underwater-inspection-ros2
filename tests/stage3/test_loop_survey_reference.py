from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))

from loop_survey_reference import (
    EARLY_RETURN_KNOTS, KNOTS, STABLE_KNOTS, TASK_SECONDS, add_crate_texture, reference, within_corridor,
)


def test_box_circuit_leaves_and_returns_to_same_view_within_corridor():
    anchor = np.array([.2, -.3, 2.5, .4])
    entry = reference(anchor, 8.)
    tip = reference(anchor, 21.)
    assert np.linalg.norm(tip[:2] - entry[:2]) > .9
    np.testing.assert_allclose(reference(anchor, TASK_SECONDS), entry)
    for t in np.linspace(0., TASK_SECONDS, 121):
        pose = reference(anchor, t)
        assert within_corridor(anchor, pose)
        assert pose[2] == anchor[2]


def test_corridor_rejects_motion_toward_box_beyond_route():
    anchor = np.array([0., 0., 2.5, 0.])
    assert within_corridor(anchor, reference(anchor, KNOTS[4, 0]))
    assert not within_corridor(anchor, np.array([1.5, -2.02, 2.5, 0.]))


def test_stable_revisit_repeats_the_approach_and_holds_within_the_same_corridor():
    anchor = np.array([.2, -.3, 2.5, .4])
    assert STABLE_KNOTS[-1,0] < 45.
    for before, after in ((6.,34.5),(7.5,36.),(10.5,39.),(14.,42.5)):
        np.testing.assert_allclose(reference(anchor,before,STABLE_KNOTS),
                                   reference(anchor,after,STABLE_KNOTS))
    for t in np.linspace(0.,STABLE_KNOTS[-1,0],257):
        assert within_corridor(anchor, reference(anchor,t,STABLE_KNOTS))


def test_texture_control_changes_only_crate_look(tmp_path):
    scene = tmp_path/'world.scn'
    scene.write_text("<scenario><looks><look name='crate_brown' rgb='1 1 1' roughness='0.85'/>"
                     "</looks><static name='storage_crate'><dimensions xyz='1 1 4'/></static></scenario>")
    original = ET.tostring(ET.parse(scene).getroot())
    add_crate_texture(scene, tmp_path)
    altered = ET.parse(scene).getroot()
    target = altered.find('./looks/look').attrib.pop('texture')
    assert Path(target).is_file()
    assert ET.tostring(altered) == original


def test_early_return_reallocates_dwell_without_changing_motion_or_corridor():
    early, stable = EARLY_RETURN_KNOTS, STABLE_KNOTS
    np.testing.assert_array_equal(early[:, 1:], stable[:, 1:])
    moving = np.any(np.diff(stable[:, 1:], axis=0) != 0, axis=1)
    np.testing.assert_array_equal(np.diff(early[:, 0])[moving], np.diff(stable[:, 0])[moving])
    assert early[-2, 0] == stable[-2, 0] - 2.
    assert early[-1, 0] - early[-2, 0] == 7.5
    assert early[-1, 0] < 45.
    anchor = np.array([.2, -.3, 2.5, .4])
    for t in np.linspace(0., early[-1, 0], 257):
        assert within_corridor(anchor, reference(anchor, t, early))
