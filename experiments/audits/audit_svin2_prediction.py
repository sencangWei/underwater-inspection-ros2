"""Audit SVIn2's non-commanding IMU prediction in a stopped SQLite recording."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
from contextlib import closing
from heapq import merge
import json
import math
from pathlib import Path
import sqlite3

from audit_hold_latency import MS, NS, source_stamp, stats
from audit_hold_smoke_truth import decode_odom


PREDICTION = '/stage2_vio/imu_prediction_shadow'
IMU = '/bluerov2/imu'
NATIVE = '/stage2_vio/okvis_odometry'
NATIVE_QUALITY = '/stage2_vio/stage2_state_quality'
TYPES = {PREDICTION: 'std_msgs/msg/String', IMU: 'sensor_msgs/msg/Imu',
         NATIVE: 'nav_msgs/msg/Odometry', NATIVE_QUALITY: 'std_msgs/msg/String'}
MAX_IMU_AGE_NS = 40 * MS
MAX_ANCHOR_AGE_NS = 250 * MS
MAX_UPDATE_GAP_NS = 50 * MS


def positive_ns(value):
    return type(value) is int and value > 0


def finite_vector(row, key, size):
    return (isinstance(value := row.get(key), list) and len(value) == size
            and all(type(x) in (float, int) and math.isfinite(x) for x in value))


def classify(row):
    if not isinstance(row, dict):
        return 'not_an_object'
    if row.get('control_valid') is not False:
        return 'not_explicitly_non_commanding'
    if not all(positive_ns(row.get(k)) for k in ('source_ns', 'clock_ns', 'anchor_ns')):
        return 'invalid_stamps'
    if not (finite_vector(row, 'position_world_m', 3) and finite_vector(row, 'velocity_world_mps', 3)
            and finite_vector(row, 'orientation_world_from_imu_xyzw', 4)):
        return 'invalid_state'
    if abs(math.hypot(*row['orientation_world_from_imu_xyzw']) - 1) > 1e-3:
        return 'invalid_orientation'
    if not row['anchor_ns'] < row['source_ns'] <= row['clock_ns']:
        return 'not_forward_and_causal'
    return None


def distribution(values):
    return {key.removesuffix('_ms'): value for key, value in stats(values).items()}


def audit_rows(predictions, imu_stamps, native_odometry, native_quality):
    """Use raw source time and observed prediction order; never align to NED truth."""
    imu = {s for s in imu_stamps if positive_ns(s)}
    native = {}
    conflicting_native = set()
    for t, sample in native_odometry:
        if t in native and native[t] != sample:
            conflicting_native.add(t)
        native[t] = sample
    quality = set()
    invalid = set()
    for record in native_quality:
        if isinstance(record, dict) and positive_ns(t := record.get('source_ns')):
            (quality if record.get('horizontal_valid') is True else invalid).add(t)
    valid_native = {t for t in quality - invalid - conflicting_native
                    if t in native and native[t].frames == ('world', 'world')}
    rejected, seen = Counter(), set()
    stamps, ages, anchors, horizons, accepted_intervals = [], [], [], [], []
    longest = []; previous = None
    ages_at_replacement = []
    position_errors, velocity_errors, attitude_errors = [], [], []
    total = 0
    for row in predictions:
        total += 1
        reason = classify(row)
        if reason:
            rejected[reason] += 1
            previous = None
            continue
        source, clock, anchor = (row[k] for k in ('source_ns', 'clock_ns', 'anchor_ns'))
        if source in seen:
            rejected['duplicate_prediction_stamp'] += 1
            previous = None
            continue
        if stamps and source < stamps[-1]:
            rejected['regressed_prediction_stamp'] += 1
            previous = None
            continue
        stamps.append(source); seen.add(source)
        imu_age, anchor_age = clock - source, clock - anchor
        ages.append(imu_age); anchors.append(anchor_age); horizons.append(source - anchor)
        failures = []
        if source not in imu:
            failures.append('no_exact_raw_imu_stamp')
        if anchor not in valid_native:
            failures.append('no_exact_valid_native_anchor')
        if imu_age > MAX_IMU_AGE_NS:
            failures.append('imu_age_exceeds_40_ms')
        if anchor_age > MAX_ANCHOR_AGE_NS:
            failures.append('anchor_age_exceeds_250_ms')
        rejected.update(failures)
        if failures:
            previous = None
            continue
        if previous and clock >= previous[1]:
            dt = source - previous[0]
            accepted_intervals.append(dt)
            ages_at_replacement.append(clock - previous[0])
            if dt <= MAX_UPDATE_GAP_NS:
                longest[-1].append(source)
            else:
                longest.append([source])
        else:
            if previous:
                rejected['regressed_publication_clock'] += 1
                previous = None
                continue
            longest.append([source])
        previous = source, clock
        # Only exact later corrections in the native immutable world/world ABI.
        # This comparison is not independent accuracy and is not a control gate.
        if source in valid_native:
            n = native[source]
            p, v, q = (row[k] for k in ('position_world_m', 'velocity_world_mps', 'orientation_world_from_imu_xyzw'))
            position_errors.append(math.dist(p, n.position))
            velocity_errors.append(math.dist(v, n.velocity))
            dot = abs(sum(a*b for a,b in zip(q, n.orientation))) / (math.hypot(*q) * math.hypot(*n.orientation))
            attitude_errors.append(math.degrees(2 * math.acos(min(1., dot))))

    n_qualified = sum(map(len, longest))
    qualified = [s for stretch in longest for s in stretch]
    intervals = [hi-lo for lo,hi in zip(stamps, stamps[1:])]
    qualified_gaps = [hi-lo for lo,hi in zip(qualified, qualified[1:])]
    longest_span = max((stretch[-1]-stretch[0] for stretch in longest), default=0)
    return dict(
        scope='non-commanding native IMU shadow; not controller admission or independent accuracy',
        control_qualified=False,
        time_basis='ROS source clock at publisher sampling, not DDS arrival at a controller',
        prediction_rows=total, decoded_unique=len(stamps), qualified_shadow_samples=n_qualified,
        rejection_reasons=dict(rejected), input_evidence=dict(raw_imu_unique=len(imu),
            optimized_odometry_unique=len(native), optimized_quality_valid_native_pairs=len(valid_native)),
        limits_ms=dict(imu_age=MAX_IMU_AGE_NS/MS, optimized_anchor_age=MAX_ANCHOR_AGE_NS/MS,
                       consecutive_update_gap=MAX_UPDATE_GAP_NS/MS),
        predicted_source_hz=((len(stamps)-1)*NS/(stamps[-1]-stamps[0]) if len(stamps)>1 else None),
        imu_age_at_publish_ms=stats(t/MS for t in ages), anchor_age_at_publish_ms=stats(t/MS for t in anchors),
        propagation_horizon_ms=stats(t/MS for t in horizons), predicted_source_interval_ms=stats(t/MS for t in intervals),
        qualified_update_interval_ms=stats(t/MS for t in accepted_intervals),
        qualified_ages_at_replacement_ms=stats(t/MS for t in ages_at_replacement),
        qualified_gaps_above_50_ms=sum(t>MAX_UPDATE_GAP_NS for t in qualified_gaps),
        max_gap_between_qualified_ms=max(qualified_gaps, default=0)/MS if qualified_gaps else None,
        first_to_last_qualified_span_s=(qualified[-1]-qualified[0])/NS if qualified else None,
        longest_consecutive_qualified_span_s=longest_span/NS,
        raw_imu_without_prediction_between_first_and_last=sum(stamps[0]<=t<=stamps[-1] and t not in seen
                                                               for t in imu) if stamps else None,
        native_correction_comparison=dict(scope='exact stamp later optimized native estimate, not truth',
            position_difference_m=distribution(position_errors), velocity_difference_mps=distribution(velocity_errors),
            attitude_difference_deg=distribution(attitude_errors)))


def bag_parts(raw):
    import yaml

    if not (raw/'metadata.yaml').is_file():
        raise ValueError('a stopped, sealed rosbag2 directory with metadata.yaml is required')
    meta = yaml.safe_load((raw/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier'] != 'sqlite3':
        raise ValueError('expected a sealed SQLite3 bag')
    parts = [raw/name for name in meta['relative_file_paths']]
    if not parts or any(p.parent != raw or p.suffix != '.db3' or p.is_symlink() or not p.is_file()
                        or Path(str(p)+'-wal').exists() or Path(str(p)+'-journal').exists() for p in parts):
        raise ValueError('bag has missing, external, or apparently open SQLite parts')
    expected = {r['topic_metadata']['name']: r['message_count'] for r in meta['topics_with_message_count']}
    return parts, expected


def read_topics(raw):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    def read_part(part):
        names = ','.join('?' for _ in TYPES)
        sql = ('SELECT m.timestamp,t.name,t.type,t.serialization_format,m.data FROM messages m '
               f'JOIN topics t ON t.id=m.topic_id WHERE t.name IN ({names}) ORDER BY m.timestamp,m.id')
        with closing(sqlite3.connect(part.as_uri()+'?mode=ro&immutable=1', uri=True)) as db:
            yield from db.execute(sql, tuple(TYPES))

    parts, expected = bag_parts(raw)
    values = {topic: [] for topic in TYPES}
    for _, name, typ, encoding, data in merge(*(read_part(p) for p in parts), key=lambda row: row[0]):
        if (typ, encoding) != (TYPES[name], 'cdr'):
            raise ValueError(f'unexpected recorded schema on {name}')
        if name == IMU:
            decoded = source_stamp(data[:12])
        elif name == NATIVE:
            decoded = decode_odom(deserialize_message(data, Odometry))
        else:
            decoded = json.loads(deserialize_message(data, String).data)
        values[name].append(decoded)
    if any(len(rows) != expected.get(k, 0) for k, rows in values.items()):
        raise ValueError('record counts disagree with the sealed bag metadata')
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='sealed bag directory or run directory containing raw/')
    parser.add_argument('--out', type=Path, help='new JSON report file')
    args = parser.parse_args()
    root = args.path.resolve()
    raw = root if (root/'metadata.yaml').is_file() else root/'raw'
    values = read_topics(raw)
    result = dict(bag=str(raw), **audit_rows(*(values[k] for k in (PREDICTION, IMU, NATIVE, NATIVE_QUALITY))))
    result = json.dumps(result, indent=2, allow_nan=False)
    if args.out:
        with args.out.open('x') as stream:
            stream.write(result+'\n')
    else:
        print(result)


if __name__ == '__main__':
    main()
