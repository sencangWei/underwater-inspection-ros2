import json
import math
import sqlite3

import cv2
import numpy as np
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

from stage1.tools.audit_bag import TOPICS, TYPES, clock_stats, main


def make_db(path, topics, messages):
    with sqlite3.connect(path) as conn:
        conn.executescript("""
            CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
            CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
        """)
        conn.executemany("INSERT INTO topics VALUES (?, ?, ?, 'cdr')", topics)
        conn.executemany("INSERT INTO messages(topic_id,timestamp,data) VALUES (?,?,?)", messages)


def test_clock_stats_does_not_hide_repeated_and_backwards_header_stamps():
    r = clock_stats([100, 100, 120, 110])
    assert r["duplicates"] == 1
    assert r["backwards"] == 1
    assert r["rate_hz"] is None


def test_audit_humble_sqlite_cdr_and_color_frames(tmp_path):
    bag = tmp_path / "synthetic bag"
    bag.mkdir()
    ids = {role: i for i, role in enumerate(TOPICS, 1)}
    topic_rows = [(ids[role], TOPICS[role], TYPES[role]) for role in TOPICS]
    epoch_ns = 1_000_000_000_000
    payloads = []
    for sample in range(4):
        for i, role in enumerate(TOPICS):
            msg = get_message(TYPES[role])()
            header_ns = epoch_ns + sample * 100_000_000
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(header_ns, 1_000_000_000)
            msg.header.frame_id = f"{role}_frame"
            if role in ("left", "right"):
                msg.width = 96
                msg.height = 72
                msg.step = 96 * 3 + 4  # Each row ends in padding; the PNG should not.
                msg.encoding = "rgb8"
                row = [255, 0, 0] * 96 + [0] * 4
                msg.data = row * 72
            elif role == "msis":
                msg.angle_min = msg.angle_max = math.radians([179, 179.9, -179.2, -178.3][sample])
                msg.range_min, msg.range_max = 0.75, 12.0
                msg.ranges = [12.0, 6.0, 0.75]
                msg.intensities = [0.0, 0.0, float(sample)]
            elif role == "pressure":
                msg.fluid_pressure = 125_000.0 + sample
            elif role == "truth":
                msg.pose.pose.position.x = float(sample)
                msg.pose.pose.orientation.w = 1.0
            payloads.append((ids[role], header_ns + 10 * i, serialize_message(msg)))
    # The outer rosbag starts at timestamp epoch_ns in its first .db3 and spans two files.
    make_db(bag / "synthetic_0.db3", topic_rows, payloads[:12])
    make_db(bag / "synthetic_1.db3", topic_rows, payloads[12:])
    out = tmp_path / "audit"
    rc = main([str(bag), "--out-dir", str(out), "--sample-at", "straight=0.2", "--roi", "target=0,0,8,8",
               "--expected-hz", "left=10", "--require-pass"])
    r = json.loads((out / "audit.json").read_text())
    assert rc == 0
    assert r["gps_absent_from_recording"]
    assert r["streams"]["left"]["bag_record_clock"]["rate_hz"] == 10.0
    assert r["streams"]["pressure"]["pressure_pa"]["median"] == 125_001.5
    beam = r["streams"]["msis"]["beam_profile"]
    assert beam["all_zero_intensity_profiles"] == 1
    assert beam["wrap_crossings"] == 1
    assert np.isclose(beam["observed_circular_coverage_deg"], 2.7)
    assert np.isclose(beam["median_abs_successive_angle_delta_deg"], .9)
    frame = r["camera_samples"]["straight"]["left"]
    assert frame["nearest_truth_by_record_clock"]["position_xyz"] == [2, 0, 0]
    assert frame["width"] == 96
    assert frame["rois"]["target"]["rect_xywh"] == [0, 0, 8, 8]
    picture = cv2.imread(str(out / frame["png"]))
    assert picture[0, 0].tolist() == [0, 0, 255]


def test_missing_inputs_wrong_type_and_recorded_gps_saved_in_failed_audit(tmp_path):
    # Presence of a GPS topic in the SQLite inventory is flagged even with zero messages.
    db = tmp_path / "failed.db3"
    nav_type = "nav_msgs/msg/Odometry"
    gps_type = "sensor_msgs/msg/NavSatFix"
    make_db(db, [(1, TOPICS["left"], nav_type), (2, "/simulation/fix", gps_type)],
            [(1, 1000, serialize_message(get_message(nav_type)()))])
    out = tmp_path / "audit"
    rc = main([str(db), "--out-dir", str(out), "--require-pass"])
    r = json.loads((out / "audit.json").read_text())
    assert rc == 1
    assert "left" in r["missing_required_roles"]
    assert r["streams"]["left"]["recorded_types_and_formats"][0]["type"] == nav_type
    assert r["gps_entries"] == [{"count": 0, "topic": "/simulation/fix", "type": gps_type}]
