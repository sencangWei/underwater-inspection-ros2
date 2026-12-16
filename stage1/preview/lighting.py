"""Add forward-facing onboard lights to a generated presentation robot."""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET


def spotlight(parent, name, frame, xyz, rpy, illuminance, cone, radius):
    if parent.find(f"light[@name='{name}']") is not None:
        raise ValueError(f"preview light already exists: {name}")
    light = ET.SubElement(parent, "light", name=name)
    ET.SubElement(light, frame, xyz=xyz, rpy=rpy)
    ET.SubElement(light, "specs", radius=radius, cone_angle=cone, illuminance=illuminance)
    ET.SubElement(light, "color", temperature="5500")
    ET.SubElement(light, "ros_service", topic=f"/stage1_preview/lights/{name}/enable")
    return light


def add_rov_lights(scene_dir, *, hold_for_display=False):
    path = scene_dir / "robot.scn"
    tree = ET.parse(path)
    robot = tree.find("robot")
    if hold_for_display:
        # No flight controller runs in the desktop demo. Keep the lamp rig underwater.
        robot.set("fixed", "true")
    for side, offset in (("port", "-0.15"), ("starboard", "0.15")):
        # The stock Stonefish spotlight points along its local +Z. Rotate to body +X.
        light = spotlight(robot, f"demo_headlight_{side}", "origin", f"0.28 {offset} -0.05",
                          "0 1.570796327 0", "1600", "75", "0.045")
        ET.SubElement(light, "link", name="base_link")
    tree.write(path, encoding="utf-8", xml_declaration=True)


def add_panel_light(scene_dir):
    """One work light near the panel lets the overview show local rather than global fill."""
    path = scene_dir / "world.scn"
    tree = ET.parse(path)
    panel = tree.find("static[@name='inspection_panel']/world_transform")
    x, y, z = map(float, panel.get("xyz").split())
    spotlight(tree.getroot(), "demo_panel_worklight", "world_transform",
              f"{x - 1.75:.4f} {y + 0.8:.4f} {z:.4f}", "0 1.570796327 -0.43",
              "1100", "60", "0.055")
    tree.write(path, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene_dir", type=Path)
    parser.add_argument("--panel-light", action="store_true")
    parser.add_argument("--hold-for-display", action="store_true")
    args = parser.parse_args()
    add_rov_lights(args.scene_dir, hold_for_display=args.hold_for_display)
    if args.panel_light:
        add_panel_light(args.scene_dir)
