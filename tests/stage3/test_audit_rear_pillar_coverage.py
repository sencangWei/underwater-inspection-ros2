from pathlib import Path
import sqlite3
import struct
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_rear_pillar_coverage import axis_hits, evaluate, image_ticks, plot, sectors


def example():
    center = np.array([0., 0., 2.])
    normals = np.array([[-1, 0, 0], [0, 1, 0], [1, 0, 0], [0, -1, 0]])
    return center, (.75, 1., 3.), center + .75*normals, normals, True


def stereo(sign, looking_in=True):
    direction = -sign if looking_in else sign
    rot = Rotation.from_matrix([[0, 0, direction], [direction, 0, 0], [0, 1, 0]])
    info = SimpleNamespace(width=200, height=200, p=(100, 0, 100, 0, 0, 100, 100))
    return tuple((np.array([sign*2, e, 2.]), rot, info) for e in (-.05, .05))


def test_camera_visit_is_not_rear_aim_or_cloud_support():
    target = example()
    points = target[2][[0, 2]]  # The rear point alone must not make a rear observation valid.
    outcome = evaluate(points, target, [stereo(-1), stereo(1, looking_in=False)])
    scores = outcome[0]
    assert scores['front_south']['supported_visible'] == 1
    assert scores['rear_north']['camera_pairs'] == 1
    assert scores['rear_north']['both_optical_axes_hit'] == 0
    assert scores['rear_north']['supported_visible'] == 0
    assert scores['rear_north']['supported_without_stereo_visibility'] == 1
    aimed = evaluate(points, target, [stereo(-1), stereo(1)])[0]
    assert aimed['rear_north']['both_optical_axes_hit'] == 1
    assert aimed['rear_north']['supported_visible'] == 1


def test_central_ray_requires_side_shell_depth_and_direction():
    target = example()
    assert axis_hits(np.array([2, 0, 2]), np.array([-1, 0, 0]), target)
    assert not axis_hits(np.array([2, 0, 4]), np.array([-1, 0, 0]), target)
    assert not axis_hits(np.array([2, 0, 2]), np.array([1, 0, 0]), target)
    assert not axis_hits(np.array([0, 0, 4]), np.array([0, 0, -1]), target)
    assert sectors(np.array([[1, 0], [0, 1], [-1, 0], [0, -1]])).tolist() == [0, 1, 2, 3]


def test_image_timestamps_only_use_raw_left_or_right_image_headers(tmp_path):
    path = tmp_path/'raw.db3'
    with sqlite3.connect(path) as db:
        db.executescript('CREATE TABLE topics (id, name, type); CREATE TABLE messages (topic_id, data);')
        db.executemany('INSERT INTO topics VALUES (?, ?, ?)', [
            (1, '/bluerov2/stereo/left/image_color', 'sensor_msgs/msg/Image'),
            (2, '/bluerov2/stereo/right/image_color', 'sensor_msgs/msg/Image'),
            (3, '/bluerov2/stereo/left/camera_info', 'sensor_msgs/msg/CameraInfo'),
        ])
        for id_, sec in [(1, 4), (2, 5), (3, 6), (1, 4)]:
            endian = b'\0\1\0\0'
            db.execute('INSERT INTO messages VALUES (?, ?)', (id_, endian + struct.pack('<iI', sec, 10) + b'pixel data'))
    assert image_ticks(path, 'left') == {4_000_000_010}
    assert image_ticks(path, 'right') == {5_000_000_010}


def test_plot_emits_png(tmp_path):
    target = example()
    outcome = evaluate(target[2], target, [stereo(-1), stereo(1)])
    img = tmp_path/'scope.png'
    plot(img, 'test-run', outcome, target, '/nonexistent')
    assert img.read_bytes().startswith(b'\x89PNG\r\n\x1a\n')
