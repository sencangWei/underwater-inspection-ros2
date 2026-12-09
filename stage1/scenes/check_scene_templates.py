#!/usr/bin/env python3
"""Static checks for rendered phase-1 scenario contracts, without starting ROS."""
from pathlib import Path
from string import Template
import xml.etree.ElementTree as ET

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
OPTIONAL = ("dvl_pub", "usbl_scene", "usbl_robot", "wake_pushes", "obstacle_off", "obstacle_on")


def check():
    contents = {name: (HERE / (name + ".xml")).read_text() for name in OPTIONAL}
    for fragment in contents.values():
        ET.fromstring("<scenario>" + fragment + "</scenario>")
    base = dict(
        jerlov=0.1, current_x=0, current_y=0, current_z=0,
        spawn_x=-5, spawn_y=0, spawn_z=2.5, camera_width=640, camera_height=480,
        scene_dir=str(HERE), usbl_scene_xml="", obstacle_xml=contents["obstacle_off"],
        dvl_xml="", usbl_robot_xml="", wake_xml="",
    )

    def render(name, values):
        return ET.fromstring(Template((HERE / (name + ".scn.in")).read_text()).substitute(values))

    world, robot = [render(name, base) for name in ("world", "robot")]
    assert world.find(".//static[@type='terrain']") is not None
    assert world.find(".//animated[@name='moving_obstacle']") is not None
    assert world.find(".//current/velocity").get("xyz") == "0 0 0"
    assert world.find(".//current/ros_subscriber").get("velocity") == "/stage1/current/velocity"
    assert robot.find("robot").get("name") == "$(arg vehicle_name)"
    sensors = {s.get("name"): s for s in robot.findall(".//sensor")}
    assert sensors.keys() == {"odometry", "dvl", "camera_left", "camera_right", "msis", "imu", "pressure"}
    assert {name: sensors[name].get("rate") for name in ("camera_left", "camera_right", "imu", "pressure")} == {
        "camera_left": "10.0", "camera_right": "10.0", "imu": "50.0", "pressure": "10.0",
    }
    assert sensors["dvl"].find("ros_publisher") is None
    assert {sensors[eye].find("ros_publisher").get("stereo_group")
            for eye in ("camera_left", "camera_right")} == {"inspection"}
    for width, height in ((640, 480), (1280, 720)):
        cameras = render("robot", base | {"camera_width": width, "camera_height": height}).findall(
            ".//sensor[@type='camera']/specs")
        assert len(cameras) == 2 and all(camera.get("resolution_x") == str(width)
                                        and camera.get("resolution_y") == str(height) for camera in cameras)
    assert len(robot.findall(".//actuator[@type='thruster']")) == 8
    assert len(robot.findall(".//actuator[@type='push']")) == 0
    propellers = robot.findall(".//actuator[@type='thruster']/propeller/mesh")
    assert {Path(mesh.get("filename")).name for mesh in propellers} == {"prop_ccw.obj", "prop_cw.obj"}
    stock_meshes = HERE.parents[1] / "third_party/stonefish_sim/stonefish_description/data/robots/bluerov2/meshes"
    for side in ("ccw", "cw"):
        template_path = HERE / f"prop_{side}.obj"
        assert sum(Path(mesh.get("filename")) == template_path for mesh in propellers) == 4
        original_lines = (stock_meshes / f"{side}.obj").read_bytes().splitlines(keepends=True)
        keep = [
            line for line in original_lines
            if line.lstrip().split(maxsplit=1)[:1] not in ([b"mtllib"], [b"usemtl"])
        ]
        assert len(original_lines) == len(keep) + 2
        assert template_path.read_bytes() == b"".join(keep)

    extended = base | {
        "obstacle_xml": contents["obstacle_on"], "wake_xml": contents["wake_pushes"],
        "dvl_xml": contents["dvl_pub"], "usbl_scene_xml": contents["usbl_scene"],
        "usbl_robot_xml": contents["usbl_robot"],
    }
    assert len(render("robot", extended).findall(".//actuator[@type='push']")) == 6
    assert render("robot", extended).find(".//sensor[@name='dvl']/ros_publisher").get("topic") == "/bluerov2/dvl"
    beacon = render("world", extended).find("comm[@name='usbl_beacon']")
    usbl = render("robot", extended).find(".//comm[@name='usbl']")
    # The pinned factory registers the angular/range-noise model as simple_usbl.
    assert usbl is not None and usbl.get("type") == "simple_usbl"
    assert beacon is not None and beacon.get("type") == "acoustic_modem"
    assert usbl.find("connect").get("device_id") == beacon.get("device_id")
    assert beacon.find("connect").get("device_id") == usbl.get("device_id")
    assert usbl.find("ros_publisher").get("topic") == "/bluerov2/usbl"
    h = cv2.imread(str(HERE / "seabed_u16.png"), cv2.IMREAD_UNCHANGED)
    assert h.shape == (73, 121) and h.dtype == np.uint16 and (h.max() - h.min()) > 10_000
    print("PASS: XML templates, 8 thrusters with geometry-preserving propeller assets, optional fragments and 16-bit terrain")


if __name__ == "__main__":
    check()
