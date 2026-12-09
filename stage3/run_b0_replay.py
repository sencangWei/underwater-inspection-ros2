"""Isolated ROS 2 replay for step 3-1 and optional B0 mapping wiring smoke."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import time

import psutil


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
STEREO_TOPICS = tuple(f'/bluerov2/stereo/{side}/{type_}' for side in ('left', 'right')
                      for type_ in ('image_color', 'camera_info'))
INPUTS = (*STEREO_TOPICS, '/bluerov2/msis/last_beam', '/clock')
PROVISIONAL = ('/stage2/feedback/odometry', '/stage2/feedback/status')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source_run', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--runtime', type=Path, default=ROOT / '.local/stage3-humble/root')
    ap.add_argument('--mapping', action='store_true')
    ap.add_argument('--transport', choices=('snapshot-shm', 'default'), default='snapshot-shm')
    ap.add_argument('--stereo-profile', choices=('baseline', 'strict-diagnostic'), default='baseline')
    args = ap.parse_args()
    if not 0 <= args.domain <= 232:
        ap.error('ROS domain must be 0–232')
    src, out, runtime = [x.resolve() for x in (args.source_run, args.output, args.runtime)]
    raw = src / 'raw'
    if not (raw / 'metadata.yaml').exists():
        ap.error('expected original B0 run with raw/metadata.yaml')
    if not all(str(src.name).startswith('B0_svin2_') and (src / 'config_snapshot' / name).is_file()
               for name in ('robot.scn', 'world.scn', 'condition.yaml')):
        ap.error('expected source-labelled B0 svin2 replay with scene snapshot')
    out.mkdir(parents=True, exist_ok=False)
    snapshot = out / 'config_snapshot'
    snapshot.mkdir()
    for name in ('robot.scn', 'world.scn', 'condition.yaml'):
        shutil.copyfile(src / 'config_snapshot' / name, snapshot / name)
    if (runtime.parent / 'versions.tsv').exists():
        shutil.copyfile(runtime.parent / 'versions.tsv', snapshot / 'runtime_versions.tsv')

    prefix = runtime / 'opt/ros/humble'
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1', PYTHONUNBUFFERED='1',
               ROS_LOG_DIR=str(out / 'roslogs'))
    for key, paths in {'AMENT_PREFIX_PATH': (prefix,),
                       'LD_LIBRARY_PATH': (prefix / 'lib', prefix / 'lib/x86_64-linux-gnu', runtime / 'usr/lib/x86_64-linux-gnu'),
                       'PYTHONPATH': (prefix / 'lib/python3.10/site-packages', prefix / 'local/lib/python3.10/dist-packages')}.items():
        env[key] = ':'.join([*map(str, paths), env.get(key, '')]).rstrip(':')
    for key in ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'ROS_DISCOVERY_SERVER'):
        env.pop(key, None)
    if args.transport == 'snapshot-shm':
        profile = snapshot / 'fastdds.xml'
        shutil.copyfile(src / 'config_snapshot/fastdds.xml', profile)
        env.update(RMW_IMPLEMENTATION='rmw_fastrtps_cpp', FASTRTPS_DEFAULT_PROFILES_FILE=str(profile))

    stereo_ns = ['--ros-args', '-r', '__ns:=/stage3/stereo']
    stereo_profile = (['-p', 'disp12_max_diff:=1', '-p', 'uniqueness_ratio:=25.0', '-p', 'speckle_range:=2']
                      if args.stereo_profile == 'strict-diagnostic' else [])
    opts = ['--mapping'] if args.mapping else []
    modes = ['--provisional-odom'] if args.mapping else []
    stereo_keys = ['left/image_rect', 'right/image_rect', 'left/camera_info', 'right/camera_info']
    jobs = {
        'capture': [sys.executable, HERE / 'capture_clouds.py', out / 'cloud_samples.npz', *opts],
        'disparity': ['ros2', 'run', 'stereo_image_proc', 'disparity_node', *stereo_ns,
                      '-p', 'stereo_algorithm:=1', *stereo_profile],
        'points': ['ros2', 'run', 'stereo_image_proc', 'point_cloud_node', *stereo_ns,
                   '-r', 'left/image_rect_color:=left/image_rect', '-p', 'avoid_point_cloud_padding:=true'],
        'inputs': [sys.executable, HERE / 'cloud_inputs.py', '--scene', snapshot / 'robot.scn', *modes],
    }
    if args.mapping:
        mapping_params = snapshot / 'rtabmap.yaml'
        mapping_params.write_text('/**:\n  ros__parameters:\n    Grid/CellSize: "0.1"\n    Grid/3D: "true"\n    Grid/Sensor: "1"\n')
        jobs['rtabmap'] = ['ros2', 'run', 'rtabmap_slam', 'rtabmap', '--ros-args', '-r', '__ns:=/stage3/map',
                           '-p', 'use_sim_time:=true', '-p', 'frame_id:=stage3_base_link', '-p', 'map_frame_id:=stage3_map',
                           '-p', 'subscribe_stereo:=true', '-p', 'subscribe_depth:=false', '-p', 'subscribe_odom:=true',
                           '-p', 'approx_sync:=false', '-p', 'publish_tf:=true', '-p', f'database_path:={out / "rtabmap.db"}',
                           '--params-file', mapping_params,
                           '-r', 'odom:=/stage3/provisional/odometry',
                           *[item for key in stereo_keys for item in ('-r', f'{key}:=/stage3/stereo/{key}')]]
    topics = [*INPUTS, *(PROVISIONAL if args.mapping else ())]
    bag = ['ros2', 'bag', 'play', raw, '--rate', '1.0', '--topics', *topics]
    process = {}
    peaks = {}
    playback_wall = None
    ret = 1
    with ExitStack() as files:
        log = files.enter_context((out / 'run.log').open('x', buffering=1))

        def start(name, cmd):
            cmd = list(map(str, cmd))
            print(shlex.join(cmd), file=log)
            fp = files.enter_context((out / f'{name}.log').open('x', buffering=1))
            p = subprocess.Popen(cmd, env=env, stdin=subprocess.DEVNULL, stdout=fp, stderr=subprocess.STDOUT, start_new_session=True)
            process[name] = p
            return p

        try:
            for name, cmd in jobs.items():
                start(name, cmd)
            time.sleep(4)
            if any(p.poll() is not None for p in process.values()):
                raise RuntimeError('required node exited before playback')
            started = time.monotonic()
            player = start('playback', bag)
            while player.poll() is None:
                if time.monotonic() - started > 100 or any(p.poll() is not None for name, p in process.items() if name != 'playback'):
                    raise RuntimeError('replay timeout or required node stopped')
                for name, p in process.items():
                    try:
                        proc = psutil.Process(p.pid)
                        group = [proc, *proc.children(recursive=True)]
                        rss = sum(x.memory_info().rss for x in group)
                        cpu = sum(x.cpu_times().user + x.cpu_times().system for x in group)
                        peaks[name] = (max(peaks.get(name, (0, 0.))[0], rss), cpu)
                    except psutil.NoSuchProcess:
                        continue
                time.sleep(.25)
            ret = player.returncode
            playback_wall = time.monotonic() - started
            time.sleep(1)
        except (RuntimeError, KeyboardInterrupt) as exc:
            print(str(exc), file=log)
        finally:
            for name, p in reversed(process.items()):
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGINT)
            for p in process.values():
                try:
                    p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGTERM)
                    p.wait(timeout=4)
            meta = dict(input_run=str(src), feedback_source='svin2' if args.mapping else 'none_cloud_geometry',
                        truth_role='excluded from DDS playback and mapping; offline diagnostic only',
                        domain=args.domain, topics=topics, transport=args.transport,
                        stereo_profile=args.stereo_profile,
                        mapping_mode='stereo_bow_wiring_no_loop_claim' if args.mapping else None,
                        wall_playback_s=playback_wall, replay_returncode=ret,
                        process_exit={key: p.returncode for key, p in process.items()},
                        peak_rss_and_last_cpu_seconds={key: dict(rss_bytes=x[0], cpu_s=x[1]) for key, x in peaks.items()})
            (out / 'run_metadata.json').write_text(json.dumps(meta, indent=2) + '\n')
    if not (out / 'cloud_samples.npz').is_file():
        return 1
    return ret


if __name__ == '__main__':
    sys.exit(main())
