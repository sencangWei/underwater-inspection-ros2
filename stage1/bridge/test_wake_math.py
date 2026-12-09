#!/usr/bin/env python3
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from wake_node import (
    PUSH_LIMIT_N, PUSH_ORIGIN_ARM_M, PUSH_SUFFIXES, delivered_wrench,
    push_values, target_wrench, thruster_geometry,
)
ROOT = Path(__file__).resolve().parents[2]


class TestWakeMath(unittest.TestCase):
    def test_reverse_coefficient_and_lever(self):
        arm = np.array([[0.0, 0.0, 0.2]])
        axis = np.array([[1.0, 0.0, 0.0]])
        np.testing.assert_allclose(
            target_wrench(np.array([10.0]), arm, axis, .04, .12),
            [-.4, 0, 0, 0, -.08, 0],
        )
        np.testing.assert_allclose(
            target_wrench(np.array([-10.0]), arm, axis, .04, .12),
            [1.2, 0, 0, 0, .24, 0],
        )

    def test_mixed_roundtrip_and_limits(self):
        a = [1.3, -2.0, 2.6, -.65, 1.16, -0.4]
        np.testing.assert_allclose(delivered_wrench(push_values(a)), a)
        np.testing.assert_allclose(delivered_wrench(push_values(np.zeros(6))), np.zeros(6))
        self.assertEqual(max(np.abs(push_values([200, 0, 0, 0, 0, 0]))), PUSH_LIMIT_N)

    def test_geometry_matches_scene(self):
        robot = ROOT / "src/underwater_inspection/scenarios/robot.scn"
        arms, axes = thruster_geometry(robot)
        self.assertEqual(arms.shape, (8, 3))
        np.testing.assert_allclose(np.linalg.norm(axes, axis=1), 1)
        wake = ROOT / "stage1/scenes/wake_pushes.xml"
        actuators = list(ET.fromstring("<root>" + wake.read_text() + "</root>"))
        self.assertEqual(len(actuators), 6)
        np.testing.assert_allclose(
            [np.linalg.norm([float(v) for v in a.find("origin").attrib["xyz"].split()]) for a in actuators],
            PUSH_ORIGIN_ARM_M,
        )
        self.assertEqual([a.find("ros_subscriber").attrib["topic"].split("/")[-1] for a in actuators], list(PUSH_SUFFIXES))


if __name__ == "__main__":
    unittest.main()
