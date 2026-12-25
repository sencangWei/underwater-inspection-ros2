"""Audit stereo acquisition and frozen settings from a sealed rosbag2 SQLite run."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import ast
from collections import Counter
from contextlib import ExitStack, closing
from heapq import merge
import json
import math
from pathlib import Path
import re
import sqlite3
import struct
import xml.etree.ElementTree as ET

from audit_hold_latency import MS, NS, source_stamp, stats


EYES = ('left', 'right')
KINDS = {'image': ('image_color', 'Image'), 'info': ('camera_info', 'CameraInfo')}
CDR_PREFIX_BYTES = 2048
EXAMPLES = 5


class CDR:
    def __init__(self, prefix):
        self.stamp = source_stamp(prefix[:12])
        if not self.stamp:
            raise ValueError('zero source stamp')
        self.endian = '<' if prefix[1] else '>'
        self.buf = prefix
        self.offset = 12

    def read(self, char, width, count=1):
        self.offset += -(self.offset - 4) % width
        values = struct.unpack_from(self.endian + str(count) + char, self.buf, self.offset)
        self.offset += width * count
        return values[0] if count == 1 else values

    def string(self):
        size = self.read('I', 4)
        end = self.offset + size
        if size == 0 or end > len(self.buf) or self.buf[end - 1] != 0:
            raise ValueError('invalid or truncated CDR string')
        value = self.buf[self.offset:end - 1].decode('utf-8')
        self.offset = end
        return value


def read_metadata(prefix, size, kind):
    msg = CDR(prefix)
    frame = msg.string()
    height, width = msg.read('I', 4, 2)
    record = dict(frame_id=frame, width=width, height=height)
    if kind == 'image':
        encoding = msg.string()
        endian = msg.read('B', 1)
        step, payload = msg.read('I', 4, 2)
        remaining = size - msg.offset - payload
        record.update(encoding=encoding, is_bigendian=endian, step=step,
                      data_bytes=payload, payload_complete=0 <= remaining <= 3)
    else:
        model = msg.string()
        n = msg.read('I', 4)
        if n > CDR_PREFIX_BYTES // 8:
            raise ValueError('invalid CameraInfo distortion length')
        if n:
            msg.read('d', 8, n)
        k = msg.read('d', 8, 9)
        msg.read('d', 8, 9)  # rectification
        p = msg.read('d', 8, 12)
        msg.read('I', 4, 6)  # binning and ROI
        msg.read('B', 1)  # ROI do_rectify
        if not 0 <= size - msg.offset <= 3:
            raise ValueError('CameraInfo CDR length disagrees with metadata')
        if not all(math.isfinite(x) for x in (*k, *p)):
            raise ValueError('non-finite CameraInfo K or P')
        record.update(k=k, p=p, distortion_model=model)
    return msg.stamp, record


def near(actual, expected):
    return len(actual) == len(expected) and all(
        math.isclose(a, b, rel_tol=0, abs_tol=1e-3) for a, b in zip(actual, expected)
    )


def run_config(run, width, height, hfov, f):
    config = run / 'config_snapshot'
    scene_path = config / 'robot.scn'
    application_path = config / 'svin2-application.yaml'
    scene = {'path': str(scene_path), 'cameras': {}}
    try:
        tree = ET.parse(scene_path)
        for eye in EYES:
            candidates = list(tree.iterfind(f".//sensor[@name='camera_{eye}']"))
            if len(candidates) != 1 or candidates[0].find('specs') is None:
                raise ValueError(f'expected one {eye} camera with specs')
            sensor = candidates[0]
            specs = sensor.find('specs').attrib
            scene['cameras'][eye] = dict(width=int(specs['resolution_x']),
                                         height=int(specs['resolution_y']),
                                         hfov_deg=float(specs['horizontal_fov']),
                                         rate_hz=float(sensor.attrib['rate']))
        scene['matches_requested'] = all(
            (camera['width'], camera['height']) == (width, height)
            and near([camera['hfov_deg']], [hfov])
            and math.isfinite(camera['rate_hz']) and camera['rate_hz'] > 0
            for camera in scene['cameras'].values()
        )
    except (OSError, ValueError, ET.ParseError, KeyError) as exc:
        scene.update(matches_requested=False, error=str(exc))

    app = {'path': str(application_path), 'native_full_raster': False}
    try:
        yaml = application_path.read_text()
        camera_section = re.search(r'^cameras:\s*\n(.*?)(?=^\S|\Z)', yaml, re.M | re.S)
        if camera_section is None:
            raise ValueError('SVIn2 cameras section not found')
        for key in ('image_dimension', 'focal_length', 'principal_point'):
            matches = re.findall(rf'^\s*{key}:\s*(\[[^\]\n]*\])', camera_section[1], re.M)
            app[key] = [ast.literal_eval(match) for match in matches]
        resize = re.findall(r'^resizeFactor:\s*([^#\s]+)', yaml, re.M)
        if len(resize) != 1:
            raise ValueError('expected one SVIn2 resizeFactor')
        app['resize_factor'] = float(resize[0])
        if not math.isfinite(app['resize_factor']):
            raise ValueError('non-finite SVIn2 resizeFactor')
        app['native_full_raster'] = (
            app['resize_factor'] == 1.0
            and app['image_dimension'] == [[width, height]] * 2
            and all(len(app[k]) == 2 and all(near(v, expected) for v in app[k])
                    for k, expected in (
                        ('focal_length', [f, f]), ('principal_point', [width / 2, height / 2])))
        )
    except (OSError, ValueError, SyntaxError, TypeError) as exc:
        app['error'] = str(exc)
    return scene, app


def read_stream(dbs, topic, msg_type, kind, expected_size, k, p, issue):
    query = ('SELECT timestamp, substr(data,1,?), length(data) FROM messages '
             'WHERE topic_id=? ORDER BY timestamp')
    rows = []
    for db in dbs:
        for topic_id, actual_type, encoding in db.execute(
            'SELECT id,type,serialization_format FROM topics WHERE name=?', (topic,)
        ):
            if (actual_type, encoding) != (f'sensor_msgs/msg/{msg_type}', 'cdr'):
                issue(f'{topic}: unexpected bag topic type/serialization', [actual_type, encoding])
                continue
            rows.append(db.execute(query, (CDR_PREFIX_BYTES, topic_id)))
    stamps, signatures, timing_flags = {}, {}, []
    last = 0
    for _, prefix, size in merge(*rows, key=lambda row: row[0]):
        try:
            stamp, meta = read_metadata(prefix, size, kind)
        except (ValueError, struct.error, TypeError) as exc:
            issue(f'{topic}: malformed CDR', str(exc))
            continue
        if stamp in stamps:
            timing_flags.append(('duplicate source stamp', stamp))
        if stamp < last:
            timing_flags.append(('source stamp regression', stamp))
        last = stamp
        stamps.setdefault(stamp, meta['frame_id'])
        signature = json.dumps(meta, sort_keys=True)
        if signature in signatures:
            signatures[signature]['count'] += 1
            continue
        signatures[signature] = dict(meta, count=1, first_source_ns=stamp)
        if (meta['width'], meta['height']) != expected_size or not meta['frame_id']:
            issue(f'{topic}: incorrect raster or empty frame ID', meta)
        if kind == 'image':
            step = expected_size[0] * 3
            if (meta['encoding'], meta['step'], meta['data_bytes'], meta['payload_complete']) != (
                    'rgb8', step, step * expected_size[1], True):
                issue(f'{topic}: not a complete tightly packed RGB8 payload', meta)
        elif not near(meta['k'], k) or not near([meta['p'][i] for i in (0, 2, 5, 6)], p):
            issue(f'{topic}: recorded intrinsics do not match the requested HFOV and pixel center', meta)
    return stamps, list(signatures.values()), timing_flags


def cadence(stamps):
    ordered = sorted(stamps)
    duration = ordered[-1] - ordered[0] if len(ordered) > 1 else 0
    return dict(
        unique=len(ordered),
        first_source_ns=ordered[0] if ordered else None,
        last_source_ns=ordered[-1] if ordered else None,
        hz=(len(ordered) - 1) * NS / duration if duration else None,
        source_gaps=stats((b - a) / MS for a, b in zip(ordered, ordered[1:])),
    )


def audit(run, width=1280, height=720, hfov=75.0, require_native_raster=False):
    if min(width, height) <= 0 or not 0 < hfov < 180:
        raise ValueError('require positive raster dimensions and 0 < hfov < 180')
    f = width / (2 * math.tan(math.radians(hfov) / 2))
    cx, cy = width / 2, height / 2
    k = [f, 0, cx, 0, f, cy, 0, 0, 1]
    result = dict(
        run=str(run),
        scope=('Acquisition metadata, exact source-stamp pairing and frozen configuration only. '
               'No pixel content, SVIn2 feature tracking, accuracy, or closed-loop claims.'),
        expected=dict(width=width, height=height, encoding='rgb8', hfov_deg=hfov, k=k,
                      require_native_raster=require_native_raster),
        streams={}, violations={},
    )

    def issue(reason, example):
        entry = result['violations'].setdefault(reason, {'count': 0, 'examples': []})
        entry['count'] += 1
        if len(entry['examples']) < EXAMPLES:
            entry['examples'].append(example)

    result['scene_config'], result['svin2_config'] = run_config(run, width, height, hfov, f)
    if not result['scene_config']['matches_requested']:
        issue('Stonefish snapshot does not match the requested profile', result['scene_config'])
    if require_native_raster and not result['svin2_config']['native_full_raster']:
        issue('SVIn2 snapshot does not preserve the requested native raster and intrinsics',
              result['svin2_config'])

    files = sorted((run / 'raw').glob('*.db3'))
    result['bag_splits'] = [str(path.relative_to(run)) for path in files]
    images, infos, observed = {}, {}, {}
    if not files:
        issue('no SQLite rosbag splits found', str(run / 'raw'))
    if files:
        try:
            with ExitStack() as stack:
                dbs = [stack.enter_context(closing(sqlite3.connect(
                    path.resolve().as_uri() + '?mode=ro', uri=True))) for path in files]
                for eye in EYES:
                    for kind, (suffix, msg_type) in KINDS.items():
                        name = f'{eye}_{kind}'
                        topic = f'/bluerov2/stereo/{eye}/{suffix}'
                        stamps, variants, flags = read_stream(
                            dbs, topic, msg_type, kind, (width, height), k, [f, cx, f, cy], issue)
                        (images if kind == 'image' else infos)[eye] = stamps
                        if not stamps:
                            issue('missing readable stereo stream', topic)
                        result['streams'][name] = dict(topic=topic, observed=cadence(stamps),
                                                      metadata=variants,
                                                      timing_flags=dict(Counter(reason for reason, _ in flags)))
                        observed[name] = stamps, flags
        except sqlite3.Error as exc:
            issue('could not read SQLite rosbag', str(exc))

    pairs = set()
    result['pairing'] = {'window_policy': 'intersection of recorded left/right image source spans'}
    if all(images.get(eye) for eye in EYES) and len(infos) == len(EYES):
        lo = max(min(images[eye]) for eye in EYES)
        hi = min(max(images[eye]) for eye in EYES)
        window = {}
        for name, (stamps, flags) in observed.items():
            capture = {stamp for stamp in stamps if lo <= stamp <= hi}
            window[name] = capture
            result['streams'][name].update(common_window=cadence(capture),
                                           excluded_before=sum(stamp < lo for stamp in stamps),
                                           excluded_after=sum(stamp > hi for stamp in stamps))
            for error, stamp in flags:
                if lo <= stamp <= hi:
                    issue(f'{name}: {error}', stamp)
        pairs = window['left_image'] & window['right_image']
        result['pairing'].update(window_ns=[lo, hi], exact_pair_cadence=cadence(pairs))
        for eye, other in (('left', 'right'), ('right', 'left')):
            for stamp in sorted(window[f'{eye}_image'] - pairs):
                issue(f'{eye} image without {other} image at exact source stamp', stamp)
            for stamp in sorted(window[f'{eye}_image'] - window[f'{eye}_info']):
                issue(f'{eye} image without CameraInfo at exact source stamp', stamp)
            for stamp in sorted(window[f'{eye}_image'] & window[f'{eye}_info']):
                if images[eye][stamp] != infos[eye][stamp]:
                    issue(f'{eye} image and CameraInfo frame IDs disagree', stamp)
        for stamp in sorted(pairs):
            if images['left'][stamp] == images['right'][stamp]:
                issue('left and right image frame IDs are identical', stamp)
    if len(pairs) < 2:
        issue('fewer than two exact stereo pairs; cadence not established', len(pairs))
    result['passed'] = not result['violations']
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='sealed run containing raw/ and config_snapshot/')
    parser.add_argument('--out', required=True, type=Path, help='new JSON artifact, never overwritten')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--hfov', type=float, default=75.0)
    parser.add_argument('--require-native-raster', action='store_true',
                        help='also require both frozen SVIn2 camera settings and resizeFactor=1')
    args = parser.parse_args()
    try:
        result = audit(args.run, args.width, args.height, args.hfov, args.require_native_raster)
        with args.out.open('x') as stream:
            json.dump(result, stream, indent=2, allow_nan=False)
            stream.write('\n')
    except (OSError, ValueError) as exc:
        parser.exit(2, f'{exc}\n')
    print(f"{'PASS' if result['passed'] else 'FAIL'} {args.out}")
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
