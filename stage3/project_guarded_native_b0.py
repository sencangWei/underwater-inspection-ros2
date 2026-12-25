"""Project verified native B0 ColorOcTree frames into a private Nav2 shadow bag."""

import argparse
from array import array
from contextlib import closing
import hashlib
import json
import math
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import sysconfig
from tempfile import TemporaryDirectory

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/export'))
from export_b0_octomap_3d import RUNTIME, check_native_file
from local_mapping_odom import BODY, ODOM, source_ns

NATIVE_TOPIC = '/stage3/shadow/guarded_octomap_full'
MAP_TOPIC = '/stage3/shadow/octomap_grid'
TF_TOPIC = '/stage3/shadow/tf'
CLOCK_TOPIC = '/clock'
TOPIC_TYPES = {
    MAP_TOPIC: 'nav_msgs/msg/OccupancyGrid',
    TF_TOPIC: 'tf2_msgs/msg/TFMessage',
    CLOCK_TOPIC: 'rosgraph_msgs/msg/Clock',
}


def slab_indices(depth, half_width, resolution):
    """Select base voxels whose z intervals intersect the half-open FLU slab."""
    if (not all(map(math.isfinite, (depth, half_width, resolution)))
            or depth < 0 or half_width <= 0 or resolution <= 0):
        raise ValueError('expected non-negative depth, positive half-width and positive resolution')

    def scaled(z):
        index = z / resolution
        nearest = round(index)
        return nearest if abs(index - nearest) < 1e-9 else index

    start = math.floor(scaled(-depth - half_width))
    stop = math.ceil(scaled(-depth + half_width))
    if stop <= start:
        raise ValueError('slab too narrow for floating-point depth')
    return start, stop


def project_slab(cells, occupied, bounds, slab):
    """Mark partially observed columns unknown unless an occupied cell is present."""
    ymin, xmin, ymax, xmax = bounds
    z_min, z_stop = slab
    width, height = xmax - xmin + 1, ymax - ymin + 1
    if width <= 0 or height <= 0 or width * height > 8_000_000:
        raise ValueError('invalid or oversized shadow grid extent')
    selection = (cells[:, 2] >= z_min) & (cells[:, 2] < z_stop)
    selected = cells[selection]
    states = occupied[selection]
    if np.any((selected[:, 0] < xmin) | (selected[:, 0] > xmax)
              | (selected[:, 1] < ymin) | (selected[:, 1] > ymax)):
        raise ValueError('native slab leaf outside fixed XY grid')
    flat = (selected[:, 1] - ymin) * width + (selected[:, 0] - xmin)
    result = np.full(width * height, -1, np.int8)
    free_counts = np.bincount(flat[~states], minlength=result.size)
    result[free_counts == z_stop - z_min] = 0
    result[flat[states]] = 100
    return result.reshape(height, width)


def bag_parts(folder):
    parts = sorted(folder.glob('*.db3'))
    if not parts:
        raise ValueError(f'no SQLite rosbag parts in {folder}')
    return parts


def open_bag_part(path):
    return closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True))


def compile_decoder(folder, runtime, log):
    binary = folder/'export_octomap_leaves'
    libraries = runtime/'usr/lib'/sysconfig.get_config_var('MULTIARCH')
    args = ['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-I', str(runtime/'usr/include'),
            str(Path(__file__).with_name('export_octomap_leaves.cpp')), '-L', str(libraries),
            f'-Wl,-rpath,{libraries}', '-loctomap', '-loctomath', '-o', str(binary)]
    print('compile native ColorOcTree decoder', file=log, flush=True)
    subprocess.run(args, stdout=log, stderr=log, check=True)
    return binary


def native_frames(native, manifest, folder, runtime, log):
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import deserialize_message

    decoder = compile_decoder(folder, runtime, log)
    payload_file, tree_file, leaves_file = (folder/name for name in ('tree.data', 'tree.ot', 'leaves.csv'))
    snapshots = manifest['snapshots']
    index = 0
    last_tick = 0
    for part in bag_parts(native/'bag'):
        with open_bag_part(part) as db:
            if db.execute('SELECT name, type FROM topics').fetchall() != [(NATIVE_TOPIC, 'octomap_msgs/msg/Octomap')]:
                raise ValueError('unexpected native bag topics')
            for tick, data in db.execute('SELECT timestamp, data FROM messages ORDER BY timestamp'):
                if index >= len(snapshots):
                    raise ValueError('unexpected native frame')
                entry = snapshots[index]
                msg = deserialize_message(data, Octomap)
                payload = msg.data.tobytes()
                if (tick <= last_tick or source_ns(msg.header.stamp) != tick or entry['tick_ns'] != tick
                        or msg.header.frame_id != ODOM or msg.binary or msg.id != 'ColorOcTree'
                        or msg.resolution != entry['resolution_m']
                        or hashlib.sha256(payload).hexdigest() != entry['sha256']):
                    raise ValueError(f'native message/provenance mismatch at {tick}')
                payload_file.write_bytes(payload)
                subprocess.run([str(decoder), str(msg.resolution), str(payload_file), str(tree_file),
                                str(leaves_file)], stdout=log, stderr=log, check=True)
                check_native_file(tree_file, payload)
                table = np.loadtxt(leaves_file, delimiter=',', skiprows=1, ndmin=2)
                if (table.shape[1] != 5 or not len(table) or not np.isfinite(table).all()
                        or not np.isin(table[:, 4], (0, 1)).all()
                        or not np.allclose(table[:, 3], msg.resolution, rtol=1e-6, atol=0)):
                    raise ValueError(f'expected unpruned base-resolution leaves at {tick}')
                indexes = table[:, :3] / msg.resolution - 0.5
                rounded = np.rint(indexes)
                if (not np.allclose(indexes, rounded, rtol=0, atol=1e-4)
                        or np.any(np.abs(rounded) > 32768)):
                    raise ValueError(f'native leaves are not on the base lattice at {tick}')
                cells = rounded.astype(np.int64)
                occupied = table[:, 4].astype(bool)
                if (len(np.unique(cells, axis=0)) != len(cells)
                        or int(occupied.sum()) != entry['observed_occupied_leaves']
                        or int((~occupied).sum()) != entry['observed_free_leaves']):
                    raise ValueError(f'decoded native leaf counts disagree with manifest at {tick}')
                yield tick, msg.resolution, cells, occupied
                last_tick, index = tick, index + 1
    if not index or index != len(snapshots) or index != manifest['messages']:
        raise ValueError('native message count disagrees with manifest')


def read_original(source):
    from rclpy.serialization import deserialize_message
    from reconstruct_stereo_surface import read_poses
    from rosgraph_msgs.msg import Clock

    poses, clocks = {}, []
    for part in bag_parts(source/'raw'):
        with open_bag_part(part) as db:
            for stamp, pose in read_poses(db).items():
                if stamp in poses:
                    raise ValueError(f'duplicate admitted pose at {stamp}')
                poses[stamp] = pose
            for data, in db.execute(
                'SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) '
                'ORDER BY timestamp, id', (CLOCK_TOPIC,),
            ):
                stamp = source_ns(deserialize_message(data, Clock).clock)
                if clocks and stamp < clocks[-1][0]:
                    raise ValueError('projector does not accept clock resets')
                clocks.append((stamp, data))
    epochs = {p[2] for p in poses.values()}
    if not clocks or not poses or len(epochs) != 1:
        raise ValueError('original raw has no clock, no admitted pose or multiple estimator epochs')
    pilot = [json.loads(line) for line in (source/'pilot.jsonl').read_text().splitlines()]

    def event_stamp(name):
        events = [item.get('source_ns') for item in pilot if item['event'] == name]
        if len(events) != 1 or type(events[0]) is not int:
            raise ValueError(f'expected a single original {name} event')
        return events[0]

    started, finished = event_stamp('task_started'), event_stamp('task_finished')
    if not clocks[0][0] <= started < finished < clocks[-1][0]:
        raise ValueError('source clock does not cover the task interval and a post-task tail')
    return poses, clocks, started, finished


def qos_profile(reliability, durability):
    return f'''- history: 1
  depth: 10
  reliability: {reliability}
  durability: {durability}
  deadline: {{sec: 9223372036, nsec: 854775807}}
  lifespan: {{sec: 9223372036, nsec: 854775807}}
  liveliness: 1
  liveliness_lease_duration: {{sec: 9223372036, nsec: 854775807}}
  avoid_ros_namespace_conventions: false
'''


def write_bag(bag, clocks, poses, frames, bounds, slab, resolution):
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.serialization import serialize_message
    from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
    from tf2_msgs.msg import TFMessage

    def fill_stamp(stamp, tick):
        stamp.sec, stamp.nanosec = divmod(tick, 1_000_000_000)

    def pose_message(tick, pose):
        position, orientation, _ = pose
        msg = TransformStamped()
        fill_stamp(msg.header.stamp, tick)
        msg.header.frame_id, msg.child_frame_id = ODOM, BODY
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = position
        (msg.transform.rotation.x, msg.transform.rotation.y,
         msg.transform.rotation.z, msg.transform.rotation.w) = orientation.as_quat()
        return TFMessage(transforms=[msg])

    def grid_message(tick, grid):
        msg = OccupancyGrid()
        fill_stamp(msg.header.stamp, tick)
        fill_stamp(msg.info.map_load_time, tick)
        msg.header.frame_id = ODOM
        msg.info.resolution = resolution
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x, msg.info.origin.position.y = bounds[1] * resolution, bounds[0] * resolution
        msg.info.origin.orientation.w = 1.0
        msg.data = array('b', grid.tobytes())
        return msg

    statistics = []
    events = [(t, 0, d) for t, d in clocks]
    events.extend((t, 1, p) for t, p in poses.items())
    events.extend((t, 2, (cells, occupied)) for t, _, cells, occupied in frames)
    events.sort(key=lambda ev: ev[:2])
    if any(t < clocks[0][0] or t > clocks[-1][0] for t, _, _ in events):
        raise ValueError('poses or maps outside original source clock range')

    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(bag), storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
    for name, cls in TOPIC_TYPES.items():
        reliability, durability = {MAP_TOPIC: (1, 1), TF_TOPIC: (1, 2), CLOCK_TOPIC: (2, 2)}[name]
        writer.create_topic(TopicMetadata(name=name, type=cls, serialization_format='cdr',
                                         offered_qos_profiles=qos_profile(reliability, durability)))
    for tick, group, data in events:
        if group == 0:
            writer.write(CLOCK_TOPIC, data, tick)
        elif group == 1:
            writer.write(TF_TOPIC, serialize_message(pose_message(tick, data)), tick)
        else:
            grid = project_slab(*data, bounds, slab)
            statistics.append(dict(source_ns=tick, occupied=int(np.count_nonzero(grid == 100)),
                                   free=int(np.count_nonzero(grid == 0)),
                                   unknown=int(np.count_nonzero(grid == -1))))
            writer.write(MAP_TOPIC, serialize_message(grid_message(tick, grid)), tick)
    del writer
    return statistics


def run(native, source, out, depth, half_width, runtime):
    native, source, out = native.resolve(), source.resolve(), out.resolve()
    manifest = json.loads((native/'summary.json').read_text())
    build = json.loads((native.parent/'summary.json').read_text())
    capture = json.loads((source/'summary.json').read_text())
    if (manifest.get('rosbag_readback_exact') is not True or manifest.get('topic') != NATIVE_TOPIC
            or manifest.get('frame') != ODOM or manifest.get('truth') != 'not used'
            or Path(build['source']).resolve() != source or build.get('feedback') != 'svin2'
            or capture.get('case') != 'B0' or capture.get('feedback_source') != 'svin2'
            or not all(capture.get(flag) is True for flag in ('completed', 'trial_run_completed', 'capture_complete'))):
        raise ValueError('expected a verified guarded native bag and its completed B0 SVIn2 source')
    if any(out.is_relative_to(parent) for parent in (native.parent, source)):
        raise ValueError('projection output cannot be inside an input artifact')

    poses, clocks, started, finished = read_original(source)
    out.mkdir()
    with (out/'run.log').open('x') as log, TemporaryDirectory(prefix='b0-shadow-') as tmp:
        frames = list(native_frames(native, manifest, Path(tmp), runtime, log))
        resolution = frames[0][1]
        if any(frame[1] != resolution for frame in frames):
            raise ValueError('cannot project changing native resolution into one fixed grid')
        slab = slab_indices(depth, half_width, resolution)
        # Use native XY extents and the actual estimated pose extent solely to allocate
        # the grid canvas. Neither later frames nor pose positions mark cells observed.
        pose_xy = np.floor(np.vstack([pose[0][:2] for pose in poses.values()]) / resolution).astype(np.int64)
        leaf_xy = [frame[2][:, :2] for frame in frames]
        xmin, ymin = np.min([xy.min(axis=0) for xy in [pose_xy, *leaf_xy]], axis=0) - 1
        xmax, ymax = np.max([xy.max(axis=0) for xy in [pose_xy, *leaf_xy]], axis=0) + 1
        bounds = tuple(map(int, (ymin, xmin, ymax, xmax)))
        stats = write_bag(out/'derived', clocks, poses, frames, bounds, slab, resolution)
        if not any(frame['occupied'] for frame in stats):
            raise ValueError('requested slab contains no occupied observations in native output')
        expected = {MAP_TOPIC: len(stats), TF_TOPIC: len(poses), CLOCK_TOPIC: len(clocks)}
        recorded = {}
        for part in bag_parts(out/'derived'):
            with open_bag_part(part) as db:
                if dict(db.execute('SELECT name, type FROM topics')) != TOPIC_TYPES:
                    raise ValueError('projected bag contains unexpected topic types')
                for topic, count in db.execute(
                    'SELECT t.name, COUNT(m.id) FROM topics t JOIN messages m ON m.topic_id=t.id GROUP BY t.name'
                ):
                    recorded[topic] = recorded.get(topic, 0) + count
        if recorded != expected or not (out/'derived'/'metadata.yaml').is_file():
            raise ValueError('projected bag failed SQLite/metadata readback')
        print(f'projection message counts {recorded}', file=log)

    shutil.copy2(source/'pilot.jsonl', out/'pilot.jsonl')
    if (native.parent/'config_snapshot').is_dir():
        shutil.copytree(native.parent/'config_snapshot', out/'config_snapshot')
    result = dict(completed=True, guarded_shadow=True, source=str(source), native_source=str(native),
                  frame=ODOM, body_frame=BODY, clock_topic=CLOCK_TOPIC, map_topic=MAP_TOPIC, tf_topic=TF_TOPIC,
                  recorded_topics=recorded, task_started_source_ns=started, task_finished_source_ns=finished,
                  first_clock_source_ns=clocks[0][0], last_clock_source_ns=clocks[-1][0],
                  resolution_m=resolution, depth_m=depth, half_width_m=half_width,
                  slab_z_index_half_open=list(slab), xy_index_bounds_yx=list(bounds),
                  feedback='svin2', truth='not used',
                  scope='offline fixed-depth conservative shadow replay; no navigation release',
                  projection='any occupied, otherwise all slab voxels free, otherwise unknown',
                  snapshots=stats)
    (out/'run_metadata.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('native_octomap', type=Path)
    cli.add_argument('source', type=Path)
    cli.add_argument('out', type=Path)
    cli.add_argument('--depth-m', type=float, default=2.5)
    cli.add_argument('--half-width-m', type=float, default=0.55)
    cli.add_argument('--runtime', type=Path, default=RUNTIME)
    args = cli.parse_args()
    result = run(args.native_octomap, args.source, args.out, args.depth_m, args.half_width_m, args.runtime)
    print(f'Wrote {result["recorded_topics"]} to {args.out/"derived"}')


if __name__ == '__main__':
    main()
