"""Export the final native estimated ColorOcTree and observed leaves from a B0 replay."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import shlex
import sqlite3
import subprocess
import sysconfig
from tempfile import TemporaryDirectory

import yaml

ROOT = Path(__file__).resolve().parents[2]
import sys
sys.path.insert(0, str(ROOT / 'stage3'))
from run_b0_live_rtabmap import HERE, RUNTIME
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, PLAY_TOPICS, SOURCE_NAME


def check_replay(source):
    doc = json.loads((source/'run_metadata.json').read_text())
    if (not doc.get('completed') or not doc.get('octomap_3d') or not doc.get('octomap_raytrace')
            or Path(doc.get('source', '')).name != SOURCE_NAME
            or set(doc.get('playback_topics', ())) != set(PLAY_TOPICS)):
        raise ValueError('expected complete ray-traced B0 native map replay with estimated-only inputs')
    bag = source/'derived'
    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topics = {row['topic_metadata']['name']: row for row in meta['topics_with_message_count']}
    native = topics.get(OCTOMAP_3D_TOPIC, {})
    if (native.get('topic_metadata', {}).get('type') != 'octomap_msgs/msg/Octomap'
            or not native.get('message_count')):
        raise ValueError('B0 replay has no full native OctoMap messages')
    return doc, [bag/name for name in meta['relative_file_paths']], native['message_count']


def map_stamp(message):
    if (message.binary or message.id != 'ColorOcTree' or message.header.frame_id != 'stage3_map'
            or not math.isfinite(message.resolution) or message.resolution <= 0. or len(message.data) == 0):
        raise ValueError('expected nonempty full ColorOcTree in stage3_map')
    tick = message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec
    if tick <= 0:
        raise ValueError('native octree has no source stamp')
    return tick


def last_map(files):
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import deserialize_message

    best, last, count = None, (0, 0), 0
    for bag in files:
        with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro', uri=True) as db:
            for stamp, cdr in db.execute(
                'SELECT messages.timestamp, messages.data FROM messages JOIN topics '
                'ON messages.topic_id=topics.id WHERE topics.name=? ORDER BY messages.id',
                (OCTOMAP_3D_TOPIC,),
            ):
                item = deserialize_message(cdr, Octomap)
                key = (map_stamp(item), stamp)
                count += 1
                if key >= last:
                    best, last = item, key
    return best, last[0], count


def check_native_file(path, payload):
    header, separator, data = path.read_bytes().partition(b'\ndata\n')
    if not separator or b'\nid ColorOcTree\n' not in header or data != payload:
        raise ValueError('native .ot header or payload round trip did not match the source tree')


def run(source, out, runtime):
    provenance, raw, expected = check_replay(source)
    message, tick, count = last_map(raw)
    if message is None or expected != count:
        raise ValueError('native map count does not match the bag manifest')
    out.mkdir()
    with (out/'run.log').open('x') as log, TemporaryDirectory(prefix='b0-octomap-') as folder:
        temp = Path(folder)
        binary = temp/'export_octomap_leaves'
        libraries = runtime/'usr/lib'/sysconfig.get_config_var('MULTIARCH')
        compile_cmd = ['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-I', str(runtime/'usr/include'),
                       str(HERE/'export_octomap_leaves.cpp'), '-L', str(libraries),
                       f'-Wl,-rpath,{libraries}', '-loctomap', '-loctomath', '-o', str(binary)]
        print(shlex.join(compile_cmd), file=log, flush=True)
        subprocess.run(compile_cmd, stdout=log, stderr=log, check=True)
        payload = message.data.tobytes()
        raw_payload = temp/'full_octomap.data'
        raw_payload.write_bytes(payload)
        leaves, native = out/'observed_leaves.csv', out/'octomap.ot'
        export_cmd = [str(binary), str(message.resolution), str(raw_payload), str(native), str(leaves)]
        print(shlex.join(export_cmd), file=log, flush=True)
        result = subprocess.run(export_cmd, stdout=subprocess.PIPE, stderr=log, text=True, check=True)
        check_native_file(native, payload)
        print(result.stdout, file=log)
    report = json.loads(result.stdout)
    report.update(source_replay=str(source), source_input_sha256=provenance['source_sha256'],
                  input_topics=provenance['playback_topics'], topic=OCTOMAP_3D_TOPIC,
                  source_stamp_ns=tick, native_map_messages=count, frame_id=message.header.frame_id,
                  coordinate_convention='ROS stage3_map XYZ, Z up; not NED depth',
                  tree_id=message.id, resolution_m=message.resolution,
                  payload_bytes=len(payload), payload_sha256=sha256(payload).hexdigest(),
                  native_file=native.name, leaf_file=leaves.name, native_payload_exact=True,
                  missing_leaf_policy='unknown; not free, including inside observed bounds',
                  scope='B0 estimated-only replay; no route, control or true pipe scene claim')
    (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source', type=Path)
    cli.add_argument('out', type=Path)
    cli.add_argument('--runtime', type=Path, default=RUNTIME)
    args = cli.parse_args()
    source, out, runtime = (p.resolve() for p in (args.source, args.out, args.runtime))
    if out.exists() or out.with_name(out.name+'_failed').exists():
        cli.error('use a fresh evidence directory')
    try:
        run(source, out, runtime)
    except Exception:
        if out.exists():
            out.rename(out.with_name(out.name+'_failed'))
        raise


if __name__ == '__main__':
    main()
