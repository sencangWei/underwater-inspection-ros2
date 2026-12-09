"""Compare named map-update presets with the frozen B0 live bag in an isolated domain."""

import argparse
from contextlib import ExitStack
import fcntl
from hashlib import sha256
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
from tempfile import gettempdir
import time

import yaml

from run_b0_live_rtabmap import DERIVED, HERE, MAP_UPDATE_PROFILES, RUNTIME, mapping_jobs, runtime_environment
from run_b0_live_rtabmap import map_config_for
from run_b0_replay import PROVISIONAL, STEREO_TOPICS


PLAY_TOPICS = ('/clock', *STEREO_TOPICS, *PROVISIONAL)
RECORD_TOPICS = ('/clock', *(topic for topic in DERIVED if topic != '/stage3/sonar/points'))
OCTOMAP_3D_TOPIC = '/stage3/map/octomap_full'
SONAR_INPUT = '/bluerov2/msis/last_beam'
SONAR_OUTPUT = '/stage3/sonar/points'
SOURCE_NAME = 'B0_svin2_live_rtabmap_01'
SURVEY_SOURCE_NAME = 'B0_svin2_multiview_survey_02'


def config_for(preset, *, octomap_raytrace=False):
    config = map_config_for(preset)
    if octomap_raytrace:
        config['/**']['ros__parameters']['Grid/RayTracing'] = 'true'
    return config


def stop(process):
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    try:
        return process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        return process.wait(timeout=3)


def metadata_counts(metadata):
    info = yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
    return {row['topic_metadata']['name']: row['message_count'] for row in info['topics_with_message_count']}


def source_counts(source, multiview_survey=False):
    expected = SURVEY_SOURCE_NAME if multiview_survey else SOURCE_NAME
    if source.name != expected:
        raise ValueError(f'expected recorded B0 source {expected}')
    if multiview_survey:
        summary = json.loads((source/'summary.json').read_text())
        if (summary.get('case') != 'B0' or summary.get('feedback_source') != 'svin2'
                or not summary.get('capture_complete') or not summary.get('trial_run_completed')):
            raise ValueError('expected the completed estimated-only B0 multiview source')
    return metadata_counts(source/'raw/metadata.yaml')


def run(source, out, runtime, domain, preset, *, octomap_raytrace=False, octomap_3d=False,
        multiview_survey=False, source_validator=None, record_sonar=False):
    raw = source/'raw'
    counts = source_counts(source,multiview_survey) if source_validator is None else source_validator(source)
    play_topics = (*PLAY_TOPICS, SONAR_INPUT) if record_sonar else PLAY_TOPICS
    if not all(counts.get(topic, 0) for topic in play_topics):
        raise ValueError('the validated source bag must have all required input topics')
    out.mkdir()
    snap = out/'config_snapshot'
    snap.mkdir()
    (out/'stage3_observer').mkdir()
    for name in ('robot.scn', 'condition.yaml', 'fastdds.xml'):
        shutil.copy2(source/'config_snapshot'/name, snap/name)
    shutil.copy2(source/'pilot.jsonl', out/'pilot.jsonl')
    shutil.copy2(raw/'metadata.yaml', snap/'source_metadata.yaml')
    if (runtime.parent/'versions.tsv').exists():
        shutil.copy2(runtime.parent/'versions.tsv', snap/'rtabmap_versions.tsv')
    (snap/'rtabmap.yaml').write_text(yaml.safe_dump(config_for(preset,octomap_raytrace=octomap_raytrace)))
    hashes = {}
    for path in sorted(raw.glob('*.db3')):
        digest = sha256()
        with path.open('rb') as blob:
            for block in iter(lambda: blob.read(1 << 20), b''):
                digest.update(block)
        hashes[path.name] = digest.hexdigest()
    env = dict(os.environ, **runtime_environment(runtime))
    for key in ('FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        env.pop(key, None)
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(snap/'fastdds.xml'),
               PYTHONUNBUFFERED='1', ROS_LOG_DIR=str(out/'roslogs'))
    commands = mapping_jobs(out, snap)
    record_topics = (*RECORD_TOPICS, OCTOMAP_3D_TOPIC) if octomap_3d else RECORD_TOPICS
    if record_sonar:
        record_topics = (*record_topics, SONAR_OUTPUT)
    commands['recorder'] = ['ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(out/'derived'), *record_topics]
    commands['playback'] = ['ros2', 'bag', 'play', str(raw), '--rate', '1.0',
                            '--disable-keyboard-controls', '--topics', *play_topics]
    metadata = dict(source=str(source), source_sha256=hashes, preset=preset, domain=domain,
                    playback_topics=play_topics, record_topics=record_topics, commands=commands,
                    octomap_raytrace=octomap_raytrace, octomap_3d=octomap_3d,
                    multiview_survey=multiview_survey,
                    playback_seconds=None, completed=False)
    processes = {}
    with ExitStack() as stack:
        log = stack.enter_context((out/'run.log').open('x', buffering=1))
        try:
            graph = subprocess.run(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '1.5'],
                                   env=env, capture_output=True, text=True, timeout=7, check=True)
            if graph.stdout.strip():
                raise RuntimeError(f'replay domain is not empty: {graph.stdout.strip()}')

            def start(name):
                cmd = commands[name]
                print(f'{name} {shlex.join(cmd)}', file=log)
                sink = stack.enter_context((out/f'{name}.log').open('x', buffering=1))
                processes[name] = subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL,
                                                    stdout=sink, stderr=subprocess.STDOUT, start_new_session=True)

            for name in ('stage3_inputs', 'rtabmap', 'stage3_observer', 'recorder'):
                start(name)
            time.sleep(3)
            start('playback')
            mark = time.monotonic()
            print(f'Replaying {preset} into {out}', flush=True)
            while processes['playback'].poll() is None:
                if any(p.poll() is not None for name, p in processes.items() if name != 'playback'):
                    raise RuntimeError('a required node stopped during playback')
                if time.monotonic()-mark > 100:
                    raise TimeoutError('playback did not finish')
                time.sleep(.1)
            metadata['playback_seconds'] = time.monotonic()-mark
            if processes['playback'].returncode != 0:
                raise RuntimeError('bag playback did not exit normally')
            time.sleep(1)
        except (OSError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as exc:
            metadata['error'] = str(exc) or type(exc).__name__
        finally:
            # Finalize observer, then close the database and rosbag. The recorder
            # remains listening until the other nodes stop.
            metadata['process_exit'] = {name: stop(processes[name])
                                        for name in ('playback','stage3_observer','rtabmap','stage3_inputs','recorder')
                                        if name in processes}
            bag = out/'derived/metadata.yaml'
            if bag.is_file():
                metadata['recorded_counts'] = metadata_counts(bag)
            metadata['completed'] = ('error' not in metadata and metadata['playback_seconds'] is not None
                                     and all(code == 0 for code in metadata['process_exit'].values())
                                     and all(metadata.get('recorded_counts', {}).get(t, 0) for t in record_topics)
                                     and (out/'stage3_observer/cloud_samples.npz').is_file())
            (out/'run_metadata.json').write_text(json.dumps(metadata, indent=2)+'\n')
    return metadata['completed']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--preset', choices=MAP_UPDATE_PROFILES, required=True)
    ap.add_argument('--octomap-raytrace', action='store_true',
                    help='offline only: enable native 3D ray tracing for observed free cells')
    ap.add_argument('--octomap-3d', action='store_true',
                    help='also record the native full ColorOcTree, not just its 2D projection')
    ap.add_argument('--multiview-survey', action='store_true',
                    help='replay the separately recorded completed B0 eastern/northern survey')
    ap.add_argument('--runtime', type=Path, default=RUNTIME)
    args = ap.parse_args()
    if args.domain not in range(1,233) or args.domain in (73,84,217,229,230,231,232):
        ap.error('use a fresh isolated ROS domain')
    src,out,runtime = (p.resolve() for p in (args.source,args.output,args.runtime))
    if out.exists() or out.with_name(f'{out.name}_failed').exists():
        ap.error('use a new evidence output, including after a failed run')
    if not (runtime/'opt/ros/humble/lib/rtabmap_slam/rtabmap').is_file():
        ap.error('the archived local RTAB-Map runtime is required')
    lock_path = Path(gettempdir())/f'stage3-b0-rtab-replay-{os.getuid()}-{args.domain}.lock'
    with lock_path.open('a') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            ap.error('another B0 replay owns this domain')
        ok = run(src, out, runtime, args.domain, args.preset, octomap_raytrace=args.octomap_raytrace,
                 octomap_3d=args.octomap_3d,multiview_survey=args.multiview_survey)
    if not ok:
        out.rename(out.with_name(f'{out.name}_failed'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
