#!/usr/bin/env python3
"""Write a B0 VIO-only smoke config from Stonefish extrinsics and recorded CameraInfo."""

import argparse
from contextlib import closing
import hashlib
import json
from math import cos, radians, sin
from pathlib import Path
import sqlite3
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo
import yaml


class OpenCVDumper(yaml.SafeDumper):
    def increase_indent(self, flow=False, indentless=False):
        return super().increase_indent(flow, False)

    def ignore_aliases(self, data):
        # OpenCV FileStorage does not accept YAML anchors or aliases.
        return True


def flow_list(dumper, value):
    if all(not isinstance(x, (dict, list)) for x in value):
        return dumper.represent_sequence("tag:yaml.org,2002:seq", value, flow_style=True)
    return dumper.represent_list(value)


OpenCVDumper.add_representer(list, flow_list)


def origin(sensor):
    element = sensor.find("origin")
    tx, ty, tz = map(float, element.attrib["xyz"].split())
    roll, pitch, yaw = map(float, element.attrib["rpy"].split())
    roll_r = np.array([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    pitch_r = np.array([[cos(pitch), 0, sin(pitch)], [0, 1, 0], [-sin(pitch), 0, cos(pitch)]])
    yaw_r = np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])
    rigid = np.eye(4)
    rigid[:3, :3] = yaw_r @ pitch_r @ roll_r
    rigid[:3, 3] = (tx, ty, tz)
    return rigid


def flat(matrix):
    return [float(x) if abs(x) >= 1e-11 else 0.0 for x in matrix.reshape(-1)]


def info_from_bag(raw, name):
    def calibration(msg):
        return (msg.header.frame_id, int(msg.width), int(msg.height), msg.distortion_model,
                tuple(map(float, msg.k)), tuple(map(float, msg.d)))

    models = set()
    for path in sorted(raw.glob("*.db3")):
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True)) as conn:
            for (data,) in conn.execute(
                "SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name=? AND t.type=?",
                (name, "sensor_msgs/msg/CameraInfo"),
            ):
                models.add(calibration(deserialize_message(data, CameraInfo)))
    if len(models) != 1:
        raise ValueError(f"{name} must contain exactly one stable calibration, got {len(models)}")
    return models.pop()


def rate(sensor):
    hz = float(sensor.attrib["rate"])
    if hz <= 0 or not hz.is_integer():
        raise ValueError("expected positive integer rate from the snapshot")
    return int(hz)


def sim_sonar_geometry(imu, msis):
    spec, settings = msis.find("specs"), msis.find("settings")
    bins = int(spec.get("bins"))
    minimum, maximum = (float(settings.get(f"range_{limit}")) for limit in ("min", "max"))
    if (msis.find("link").get("name") != "base_link" or bins != 500 or
            spec.get("output_format") != "uint8" or (minimum, maximum) != (0.75, 20.0)):
        raise ValueError("MSIS snapshot must match the explicitly supported B0 native range grid")
    optical = origin(msis)
    optical[:3, :3] = optical[:3, [2, 0, 1]]  # +X forward, +Y right, +Z down
    return dict(T_SSo=flat(np.linalg.inv(origin(imu)) @ optical),
                association_half_azimuth_rad=radians(float(spec.get("horizontal_beam_width"))) / 2,
                association_half_elevation_rad=radians(float(spec.get("vertical_beam_width"))) / 2,
                association_range_gate_m=3 * (maximum - minimum) / (bins - 1))


def generate(run, template):
    root = ET.parse(run / "config_snapshot/robot.scn").getroot()
    names = ("camera_left", "camera_right", "imu")
    left, right, imu = sensors = [root.find(f".//sensor[@name='{name}']") for name in names]
    if any(s is None or s.find("link").get("name") != "base_link" for s in sensors):
        raise ValueError("expected both cameras and IMU attached to base_link")
    if rate(left) != rate(right):
        raise ValueError("the stereo rates differ")
    t_bs = origin(imu)
    config = yaml.safe_load(template.read_text().split("\n", 1)[1])
    if not isinstance(config, dict) or len(config["cameras"]) != 2:
        raise ValueError("expected the pinned OKVIS two-camera YAML template")
    config["cameras"] = []
    frames = []
    for eye, sensor in (("left", left), ("right", right)):
        frame, width, height, model, k, d = info_from_bag(run/"raw", f"/bluerov2/stereo/{eye}/camera_info")
        if model != "plumb_bob" or len(d) < 4 or any(d[4:]):
            raise ValueError(f"cannot losslessly express {eye} distortion as 4-coefficient radialtangential")
        if not all(np.isfinite((*k, *d))) or min(k[0], k[4]) <= 0 or k[1] != 0:
            raise ValueError("invalid pinhole camera matrix")
        if (width, height) != (int(sensor.find("specs").get("resolution_x")),
                               int(sensor.find("specs").get("resolution_y"))):
            raise ValueError("recorded dimensions differ from scene snapshot")
        # Stonefish Camera uses optical +Z forward and -Y up directly from this pose.
        t_sc = np.linalg.inv(t_bs) @ origin(sensor)
        config["cameras"].append(dict(T_SC=flat(t_sc), image_dimension=[width, height],
                                      distortion_coefficients=list(d[:4]), distortion_type="radialtangential",
                                      focal_length=[k[0], k[4]], principal_point=[k[2], k[5]]))
        frames.append(frame)
    config["camera_params"]["camera_rate"] = rate(left)
    config["camera_params"]["timestamp_tolerance"] = 0.0
    config["imu_params"].update(T_BS=flat(t_bs), imu_rate=rate(imu), g=9.81)
    config["publishing_options"]["publish_rate"] = min(rate(imu), 10)
    config["publishing_options"]["publishImuPropagatedState"] = False
    config.update(imageDelay=0.0, displayImages=False, publishDebugImages=False, useDriver=False,
                  isSonarUsed=False, isDepthUsed=False, isRelocalization=False)
    provenance = {"run": str(run), "template": str(template),
                  "template_sha256": hashlib.sha256(template.read_bytes()).hexdigest(),
                  "camera_info_frames": frames, "cameras": config["cameras"],
                  "geometry_source": "recorded CameraInfo and robot.scn origins; T_SC = inverse(T_BS) * T_BC",
                  "tuning_limit": "upstream example noise priors and optimization defaults, not measured calibration",
                  "scope": "vision and raw IMU ROS2 startup only; sonar/depth disabled"}
    return config, provenance


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("template", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--with-sim-depth", action="store_true",
                        help="enable the explicitly configured Stonefish gauge-pressure adapter")
    parser.add_argument("--with-sim-sonar", action="store_true",
                        help="enable the experimental Stonefish MSIS adapter on matching native grids")
    args = parser.parse_args()
    config, provenance = generate(args.run, args.template)
    if args.with_sim_depth:
        config["isDepthUsed"] = True
        provenance["scope"] = "vision, raw IMU and simulated pressure depth; sonar disabled"
    if args.with_sim_sonar:
        scene = ET.parse(args.run / "config_snapshot/robot.scn")
        config["sonar_params"] = sim_sonar_geometry(
            scene.find(".//sensor[@name='imu']"), scene.find(".//sensor[@name='msis']"))
        config["isSonarUsed"] = True
        provenance["sonar_geometry"] = config["sonar_params"]
        provenance["sonar_geometry_source"] = (
            "robot.scn IMU and MSIS origins; optical columns [Z, X, Y], fan half widths from specs; "
            "three native bins for experimental association only, not a noise calibration")
        provenance["scope"] = ("vision, raw IMU and experimental simulated sonar"
                               + (" with simulated pressure depth" if args.with_sim_depth else " without depth"))
    output = "%YAML:1.0\n" + yaml.dump(config, Dumper=OpenCVDumper, sort_keys=False)
    # Check using the same parser family as OKVIS before writing the config.
    parsed = cv2.FileStorage(output, cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)
    if not parsed.isOpened() or parsed.getNode("cameras").size() != 2 or not parsed.getNode("imageDelay").isReal():
        raise ValueError("generated configuration did not parse as OpenCV stereo YAML")
    parsed.release()
    with args.output.open("x") as file:
        file.write(output)
    with args.output.with_suffix(".provenance.json").open("x") as file:
        json.dump(provenance, file, indent=2)
        file.write("\n")


if __name__ == "__main__":
    main()
