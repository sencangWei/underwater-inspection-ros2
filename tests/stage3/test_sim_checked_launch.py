"""The verified volume is fixed, never shifts with the pilot or clears obstacles."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from sim_checked_launch import check_launch, overlay


def test_fixed_checked_capsule_does_not_erase_conflicts_or_fill_exterior():
    grid = np.full((40, 32, 32), -1, dtype=np.int8)
    origin = np.array([-1.5, -1.5, -4.])
    grid[15,15,15] = 1
    raw = np.zeros(grid.shape, bool)
    raw[21,15,15] = True
    checked = overlay(grid, origin, raw)
    assert checked[15,15,15] == 1 and checked[18,15,15] == -1
    assert checked[21,15,15] == checked[24,15,15] == -1
    assert checked[28,15,15] == 0
    assert checked[29,15,15] == -1  # outer corner outside the capsule
    assert checked[35,15,15] == -1  # blind goal
    assert np.array_equal(overlay(grid[8:], origin+[.8,0,0], raw[8:]), checked[8:])
    assert not (grid == 0).any()


def test_only_static_clear_launch_accepted(tmp_path):
    root = ET.fromstring("""<scenario>
      <include file="robot.scn"><arg name="vehicle_name" value="bluerov2"/>
        <arg name="xyz" value="4 2 2.5"/><arg name="rpy" value="0 0 0"/></include>
      <static name="wall" type="box"><dimensions xyz="0.2 1 1"/>
        <world_transform xyz="6 2 2.5" rpy="0 0 0"/></static></scenario>""")
    world = tmp_path/'world.scn'
    ET.ElementTree(root).write(world)
    check_launch(world)
    root.find('static/world_transform').set('xyz','5.75 2 2.5')
    ET.ElementTree(root).write(world)
    with pytest.raises(ValueError):
        check_launch(world)
    root.remove(root.find('static'))
    ET.SubElement(root, 'dynamic')
    ET.ElementTree(root).write(world)
    with pytest.raises(ValueError):
        check_launch(world)


def test_clutter_needs_compact_matching_highlights_in_both_eyes():
    from sim_checked_launch import stereo_clutter
    a = np.full((64, 80), 35, np.uint8)
    a[10:15, 40:45] = 150
    a[23:58, 40:43] = 190  # thin pipe, not an isolated speck
    b = np.roll(a, -10, axis=1)
    u, v = np.array([42, 41, 42]), np.array([12, 35, 12])
    assert stereo_clutter(a, b, u, v, np.array([10.,10.,30.])).tolist() == [True,False,False]
    assert not stereo_clutter(a, np.zeros_like(b), u, v, 10.).any()


def test_preflight_veto_preserves_real_hits_and_non_clutter_evidence():
    from sim_checked_launch import launch_conflicts
    grid = dict(weak_hits=np.array([1,1,1,1,0]), pending_weak=np.ones(5,bool),
                hit_count=np.array([0,1,0,0,0]), raw_sonar=np.array([0,0,1,0,0],bool))
    observed = np.array([0,0,0,1,1],bool)
    assert launch_conflicts(grid, observed).tolist() == [False,True,True,True,True]
