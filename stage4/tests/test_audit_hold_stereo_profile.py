import json
import math
from pathlib import Path
import sqlite3
import struct
import subprocess
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import audit_hold_stereo_profile as audit


WIDTH, HEIGHT = 1280, 720
F = WIDTH / (2 * math.tan(math.radians(75) / 2))
T = 1_000_000_000
DT = 100_000_000
SCHEMA = '''
CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
CREATE TABLE messages(topic_id INTEGER, timestamp INTEGER, data BLOB);
'''


class CDR:
    def __init__(self, stamp, frame, big):
        self.buf = bytearray(b'\0\0\0\0' if big else b'\0\1\0\0')
        self.endian = '>' if big else '<'
        self.write('iI', 4, *divmod(stamp, audit.NS))
        self.string(frame)
        self.write('II', 4, HEIGHT, WIDTH)

    def write(self, fmt, width, *values):
        self.buf.extend(b'\0' * (-(len(self.buf) - 4) % width))
        self.buf.extend(struct.pack(self.endian + fmt, *values))

    def string(self, value):
        data = value.encode() + b'\0'
        self.write('I', 4, len(data))
        self.buf.extend(data)


def payload(eye, kind, stamp, *, fault=None, big=False):
    cdr = CDR(stamp, 'wrong-frame' if fault == 'frame' else eye, big)
    if kind == 'image':
        step = WIDTH * 3
        raw_bytes = step * HEIGHT
        cdr.string('bgr8' if fault == 'encoding' else 'rgb8')
        cdr.write('B', 1, int(big))
        cdr.write('II', 4, step, raw_bytes)
        return bytes(cdr.buf), raw_bytes - int(fault == 'truncated')
    cdr.string('plumb_bob')
    cdr.write('I', 4, 5)
    cdr.write('5d', 8, 0, 0, 0, 0, 0)
    focal = F / 2 if fault == 'intrinsics' else F
    cdr.write('9d', 8, focal, 0, WIDTH / 2, 0, focal, HEIGHT / 2, 0, 0, 1)
    cdr.write('9d', 8, 1, 0, 0, 0, 1, 0, 0, 0, 1)
    cdr.write('12d', 8, focal, 0, WIDTH / 2, 0, 0, focal, HEIGHT / 2, 0, 0, 0, 1, 0)
    cdr.write('6I', 4, 0, 0, 0, 0, HEIGHT, WIDTH)
    cdr.write('B', 1, 0)
    return bytes(cdr.buf), 0


def bag(path, entries):
    with sqlite3.connect(path) as db:
        db.executescript(SCHEMA)
        topics = {}
        for eye, kind, stamp, fault, big in entries:
            suffix, msg_type = audit.KINDS[kind]
            topic = f'/bluerov2/stereo/{eye}/{suffix}'
            if topic not in topics:
                topic_id = len(topics) + 1
                topics[topic] = topic_id
                db.execute('INSERT INTO topics VALUES (?,?,?,?)',
                           (topic_id, topic, f'sensor_msgs/msg/{msg_type}', 'cdr'))
            header, data_size = payload(eye, kind, stamp, fault=fault, big=big)
            # Prefix offsets differ across topics. Recorder timestamp must not be
            # mistaken for sample time, or otherwise valid stereo pairs vanish.
            arrival = stamp + 100 * list(topics).index(topic)
            db.execute('INSERT INTO messages VALUES (?,?,CAST(? || zeroblob(?) AS BLOB))',
                       (topics[topic], arrival, header, data_size))


def stereo(stamp, faults=None):
    faults = faults or {}
    return [
        (eye, kind, stamp, faults.get((eye, kind)), eye == 'right')
        for eye in audit.EYES for kind in audit.KINDS
        if faults.get((eye, kind)) != 'missing'
    ]


@pytest.fixture
def run(tmp_path):
    snap = tmp_path / 'config_snapshot'
    snap.mkdir()
    (tmp_path / 'raw').mkdir()
    (snap / 'robot.scn').write_text('<scenario><robot>' + ''.join(
        f'<sensor name="camera_{eye}" rate="10" type="camera"><specs '
        f'resolution_x="{WIDTH}" resolution_y="{HEIGHT}" horizontal_fov="75"/>'
        '</sensor>' for eye in audit.EYES
    ) + '</robot></scenario>')
    (snap / 'svin2-application.yaml').write_text(
        '%YAML:1.0\ncameras:\n' + 2 * (
            '  - T_SC: []\n'
            f'    image_dimension: [{WIDTH}, {HEIGHT}]\n'
            f'    focal_length: [{F}, {F}]\n'
            f'    principal_point: [{WIDTH / 2}, {HEIGHT / 2}]\n'
        ) + 'camera_params:\n  camera_rate: 10\nresizeFactor: 1.0\n'
    )
    return tmp_path


def test_720p_across_splits_with_partial_startup_and_tail(run):
    bag(run / 'raw' / 'raw_0.db3', [('left', 'image', T - DT, None, False)] + stereo(T)
        + [entry for entry in stereo(T + DT) if entry[:2] == ('left', 'image')])
    bag(run / 'raw' / 'raw_1.db3', [
        entry for entry in stereo(T + DT) if entry[:2] != ('left', 'image')
    ] + stereo(T + 3 * DT) + [('right', 'image', T + 4 * DT, None, True)])
    artifact = run / 'stereo_profile.json'
    cmd = [sys.executable, audit.__file__, str(run), '--out', str(artifact), '--require-native-raster']
    first = subprocess.run(cmd, capture_output=True, text=True, check=True)
    assert 'PASS' in first.stdout
    report = json.loads(artifact.read_text())
    assert report['passed']
    assert len(report['bag_splits']) == 2
    assert report['streams']['left_image']['excluded_before'] == 1
    assert report['streams']['right_image']['excluded_after'] == 1
    assert report['streams']['left_image']['metadata'][0]['data_bytes'] == 2_764_800
    assert report['streams']['right_info']['metadata'][0]['k'][0] == pytest.approx(F)
    assert report['pairing']['exact_pair_cadence']['unique'] == 3
    assert report['pairing']['exact_pair_cadence']['hz'] == pytest.approx(2 / .3)
    assert report['pairing']['exact_pair_cadence']['source_gaps']['max_ms'] == 200
    assert subprocess.run(cmd, capture_output=True).returncode == 2


@pytest.mark.parametrize('fault,expected', [
    ({('right', 'image'): 'missing'}, 'left image without right image at exact source stamp'),
    ({('right', 'info'): 'missing'}, 'right image without CameraInfo at exact source stamp'),
    ({('left', 'image'): 'encoding'}, 'not a complete tightly packed RGB8 payload'),
    ({('left', 'image'): 'truncated'}, 'not a complete tightly packed RGB8 payload'),
    ({('right', 'info'): 'intrinsics'}, 'recorded intrinsics do not match'),
    ({('right', 'info'): 'frame'}, 'image and CameraInfo frame IDs disagree'),
])
def test_internal_drop_and_bad_measurements_fail_gate(run, fault, expected):
    bag(run / 'raw' / 'raw_0.db3', stereo(T) + stereo(T + DT, fault) + stereo(T + 2 * DT))
    report = audit.audit(run)
    assert not report['passed']
    assert any(expected in reason for reason in report['violations'])


def test_bag_native_resolution_and_svin2_native_input_are_distinct(run):
    application = run / 'config_snapshot' / 'svin2-application.yaml'
    application.write_text(application.read_text().replace('resizeFactor: 1.0', 'resizeFactor: 0.75'))
    bag(run / 'raw' / 'raw_0.db3', stereo(T) + stereo(T + DT))
    assert audit.audit(run)['passed']
    report = audit.audit(run, require_native_raster=True)
    assert not report['passed']
    assert report['svin2_config']['resize_factor'] == .75
    assert report['pairing']['exact_pair_cadence']['unique'] == 2


def test_requested_scene_does_not_substitute_for_recorded_data(run):
    report = audit.audit(run, require_native_raster=True)
    assert not report['passed']
    assert report['scene_config']['matches_requested']
    assert report['svin2_config']['native_full_raster']
    assert 'no SQLite rosbag splits found' in report['violations']
