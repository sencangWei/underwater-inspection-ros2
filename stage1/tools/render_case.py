#!/usr/bin/env python3
"""Expand one sea-condition configuration into a run-local Stonefish XML snapshot."""
import argparse
import math
import shutil
from pathlib import Path
from string import Template
from xml.etree import ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
CASES = ("B0", "B1", "T1", "T2", "T4", "S1", "D1", "T5", "T3")
CAMERA_PROFILES = {"480p": (640, 480), "720p": (1280, 720)}


def number(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("scene parameter must be finite")
    return value


def vector(values):
    if len(values) != 3:
        raise ValueError("expected three NED components")
    return tuple(number(value) for value in values)


def load_case(case, spawn=None, wake=False):
    config = yaml.safe_load((ROOT / "config" / (case + ".yaml")).read_text())
    if config["case"] != case or not 0 <= number(config["jerlov"]) <= 1:
        raise ValueError("invalid case ID or Jerlov value")
    config["current"]["ned_mps"] = list(vector(config["current"]["ned_mps"]))
    config["spawn_ned_m"] = list(vector(spawn if spawn is not None else config["spawn_ned_m"]))
    if wake:
        config["features"]["wake"] = True
    current = config["current"]
    if current["profile"] == "sine_y":
        if any(number(current[key]) <= 0 for key in ("period_s", "update_hz", "y_amplitude_mps")):
            raise ValueError("sine profile requires positive period, update frequency and amplitude")
    elif current["profile"] == "varying_horizontal":
        mode = current["variation"]
        if mode not in ("speed", "bearing", "both") or type(current["seed"]) is not int:
            raise ValueError("varying current needs speed, bearing, or both and an integer seed")
        if not math.hypot(*current["ned_mps"][:2]) > 0 or current["ned_mps"][2] != 0:
            raise ValueError("varying horizontal current needs nonzero initial speed and zero downward flow")
        keys = ["update_hz"]
        if mode in ("speed", "both"):
            lo, hi = map(number, current["speed_bounds_mps"])
            if not 0 < lo < math.hypot(*current["ned_mps"][:2]) < hi:
                raise ValueError("varying speed band must contain the positive initial speed")
            current["speed_bounds_mps"] = [lo, hi]
            keys.append("speed_knot_s")
        if mode in ("bearing", "both"):
            keys += ["bearing_knot_s", "bearing_half_span_deg"]
            if number(current["bearing_half_span_deg"]) >= 180:
                raise ValueError("varying current needs a bearing half-span below 180 degrees")
        for key in keys:
            current[key] = number(current[key])
            if current[key] <= 0:
                raise ValueError(f"varying current needs positive {key}")
    elif current["profile"] != "uniform":
        raise ValueError("unknown flow profile")
    return config


def feature_snippet(scenes, enabled, files):
    if not enabled:
        return ""
    for name in files:
        candidate = scenes / name
        if candidate.is_file():
            return candidate.read_text()
    raise ValueError(f"enabled feature snippet is absent: {files}")


def render_case(config, output):
    scenes = ROOT / "scenes"
    camera_width, camera_height = CAMERA_PROFILES[config.get("camera_profile", "480p")]
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    cx, cy, cz = config["current"]["ned_mps"]
    sx, sy, sz = config["spawn_ned_m"]
    features = config["features"]
    common = dict(scene_dir=output, jerlov=config["jerlov"], current_x=cx, current_y=cy, current_z=cz,
                  spawn_x=sx, spawn_y=sy, spawn_z=sz)
    values = common | {
        "camera_width": camera_width,
        "camera_height": camera_height,
        "dvl_xml": feature_snippet(scenes, features["dvl"], ("dvl.xml", "dvl_optional.xml", "dvl_publisher.xml", "dvl_pub.xml")),
        "usbl_robot_xml": feature_snippet(scenes, features["usbl"], ("usbl_robot.xml",)),
        "usbl_scene_xml": feature_snippet(scenes, features["usbl"], ("usbl_scene.xml",)),
        "obstacle_xml": (scenes / ("obstacle_on.xml" if features["moving_obstacle"] else "obstacle_off.xml")).read_text(),
        "wake_xml": feature_snippet(scenes, features["wake"], ("wake_pushes.xml",)),
    }
    for filename in ("world.scn", "robot.scn"):
        source = scenes / (filename + ".in")
        expanded = Template(source.read_text()).substitute(values)
        ET.fromstring(expanded)
        (output / filename).write_text(expanded)
    for asset in ("seabed_u16.png", "prop_cw.obj", "prop_ccw.obj",
                  "concrete_moss_diff_2k.jpg", "concrete_moss_nor_gl_2k.jpg",
                  "concrete_diff_2k.jpg", "concrete_nor_gl_2k.jpg"):
        shutil.copyfile(scenes / asset, output / asset)
    (output / "condition.yaml").write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False))
    return output / "world.scn"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES)
    parser.add_argument("output", type=Path)
    parser.add_argument("--spawn", type=float, nargs=3)
    parser.add_argument("--wake", action="store_true")
    parser.add_argument("--camera-profile", choices=CAMERA_PROFILES, default="480p")
    args = parser.parse_args()
    config = load_case(args.case, args.spawn, args.wake)
    config["camera_profile"] = args.camera_profile
    print(render_case(config, args.output))


if __name__ == "__main__":
    main()
