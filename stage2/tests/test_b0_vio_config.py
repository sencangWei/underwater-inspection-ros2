from pathlib import Path
import sqlite3
import sys
from xml.etree import ElementTree as ET

import cv2
import numpy as np
from rclpy.serialization import serialize_message
from sensor_msgs.msg import FluidPressure, LaserScan
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import generate_b0_vio_config as cfg
import run_b0_vio_smoke as smoke


def test_camera_optical_frame_matches_body_axes():
    camera = ET.fromstring('<sensor><origin xyz="0.30 -0.06 0.0" '
                           'rpy="1.57079632679 0 1.57079632679"/></sensor>')
    transform = cfg.origin(camera)
    assert np.allclose(transform[:3, :3], [[0, 0, 1], [1, 0, 0], [0, 1, 0]], atol=1e-10)
    assert np.allclose(transform[:3, 3], [.30, -.06, 0])
    assert np.isclose(np.linalg.det(transform[:3, :3]), 1)


def test_yaml_keeps_camera_sequence_and_real_zero_delay():
    text = "%YAML:1.0\n" + yaml.dump(
        {"cameras": [{"T_SC": cfg.flat(np.eye(4))}] * 2, "imageDelay": 0.0},
        Dumper=cfg.OpenCVDumper, sort_keys=False)
    storage = cv2.FileStorage(text, cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)
    assert storage.isOpened() and storage.getNode("cameras").size() == 2
    assert storage.getNode("imageDelay").isReal() and storage.getNode("imageDelay").real() == 0
    storage.release()


def test_vio_input_whitelist_excludes_truth_and_control():
    assert len(set(smoke.INPUTS)) == 8 and smoke.INPUTS.count("/clock") == 1
    assert not set(smoke.FORBIDDEN) & set(smoke.INPUTS)
    assert smoke.ODOM not in smoke.INPUTS


def test_depth_factor_audit_rejects_reused_and_future_samples(tmp_path):
    db = tmp_path / "raw_0.db3"
    density, gravity = 1031.0, 9.81
    with sqlite3.connect(db) as connection:
        connection.execute("CREATE TABLE topics(id INTEGER, name TEXT, type TEXT)")
        connection.execute("INSERT INTO topics VALUES(1, '/bluerov2/pressure', 'sensor_msgs/msg/FluidPressure')")
        connection.execute("CREATE TABLE messages(topic_id INTEGER, data BLOB)")
        for second, value in ((10, 2.5), (11, 2.6)):
            msg = FluidPressure()
            msg.header.stamp.sec = second
            msg.fluid_pressure = density * gravity * value
            connection.execute("INSERT INTO messages VALUES(1,?)", (serialize_message(msg),))
    logs = ("[STAGE2_DEPTH_FACTOR] frame_ns=10010000000 first_ns=10000000000 last_ns=10000000000 count=1 mean_m=2.5\n"
            "[STAGE2_DEPTH_FACTOR] frame_ns=10200000000 first_ns=10000000000 last_ns=10000000000 count=1 mean_m=2.5\n"
            "[STAGE2_DEPTH_FACTOR] frame_ns=10900000000 first_ns=11000000000 last_ns=11000000000 count=1 mean_m=2.6\n")
    assert [f["matches_source_bag"] for f in smoke.audit_depth_factors(tmp_path, logs, density, gravity)] == [True, False, False]


def test_sim_sonar_forward_right_frame_and_gates():
    scene = ET.fromstring("""
    <root>
      <sensor name="imu"><origin xyz="0 0 0" rpy="0 0 0"/></sensor>
      <sensor name="msis">
        <origin xyz="0.25 0 -0.18" rpy="1.57079632679 0 1.57079632679"/>
        <link name="base_link"/>
        <specs bins="500" output_format="uint8" horizontal_beam_width="2" vertical_beam_width="25"/>
        <settings range_min="0.75" range_max="20"/>
      </sensor>
    </root>
    """)
    data = cfg.sim_sonar_geometry(*scene)
    transform = np.array(data["T_SSo"]).reshape(4, 4)
    assert np.allclose(transform[:3, :3], np.eye(3))
    assert np.allclose(transform[:3, 3], [.25, 0., -.18])
    assert np.isclose(data["association_half_elevation_rad"], np.deg2rad(12.5))
    assert np.isclose(data["association_half_azimuth_rad"], np.deg2rad(1))
    assert np.isclose(data["association_range_gate_m"], 3*19.25/499)


def test_sonar_factor_audit_matches_native_bin_and_rejects_reuse(tmp_path):
    with sqlite3.connect(tmp_path / "raw_0.db3") as db:
        db.execute("CREATE TABLE topics(id INTEGER, name TEXT, type TEXT)")
        db.execute("INSERT INTO topics VALUES(1, ?, 'sensor_msgs/msg/LaserScan')", (smoke.SONAR,))
        db.execute("CREATE TABLE messages(topic_id INTEGER, data BLOB)")
        msg = LaserScan()
        msg.header.frame_id = "bluerov2/msis"
        msg.header.stamp.sec = 2
        msg.ranges = [7.0, 3.25]
        msg.angle_min = -0.25
        db.execute("INSERT INTO messages VALUES(1, ?)", (serialize_message(msg),))
    log = ("[SVIN_SONAR_INPUT] stamp_ns=2000000000 status=accepted_candidate_only index=1 range_m=3.25 heading_rad=-0.25\n"
           "[STAGE2_SONAR_WINDOW] begin_ns=1900000000 frame_ns=2050000000 candidate_count=1 "
           "timestamp_rejections_total=0 buffer_overflows_total=0\n"
           "[STAGE2_SONAR_FACTOR] frame_ns=2050000000 beam_ns=2000000000 range_m=3.25 heading_rad=-0.25 "
           "landmark_id=5 beam_origin_delta_m=0.025\n"
           "[STAGE2_SONAR_FACTOR] frame_ns=2050000000 beam_ns=2000000000 range_m=3.25 heading_rad=-0.25 "
           "landmark_id=6 beam_origin_delta_m=0.025\n")
    audit = smoke.audit_sonar_factors(tmp_path, log)
    assert audit["candidate_sources_match"]
    assert [f["matches_source_and_window"] for f in audit["factors"]] == [True, False]
    assert not smoke.audit_sonar_factors(tmp_path, log.replace("index=1", "index=0"))["candidate_sources_match"]
