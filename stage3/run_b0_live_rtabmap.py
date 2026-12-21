"""Run live B0 Stonefish, SVIn2 and RTAB-Map using the unchanged Stage 2 pilot."""

import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import threading
from wait_camera import wrap as wait_camera_wrap
import time
from types import ModuleType

import psutil
import yaml

from b0_live_runner_observer import DERIVED, LIVE_TF, LIVE_TF_STATIC
from contour_survey_reference import CONTACTS, PHASE2
from loop_survey_reference import LOOP_ROUTES, add_crate_texture
from run_b0_contour_survey import PROFILE, ROOT, SOURCE


HERE = Path(__file__).resolve().parent
EVIDENCE = ROOT/'evidence/phase3'
RUNTIME = ROOT/'.local/stage3-humble/root'
STEREO = ('left/image_rect', 'right/image_rect', 'left/camera_info', 'right/camera_info')
PRIVATE_TF = ('-r', f'/tf:={LIVE_TF}', '-r', f'/tf_static:={LIVE_TF_STATIC}')
MAP_CONFIG = '/**:\n  ros__parameters:\n    Grid/CellSize: "0.1"\n    Grid/3D: "true"\n    Grid/Sensor: "1"\n'
MAP_UPDATE_PROFILES = {
    'default': {},
    'linear-half': {'RGBD/LinearUpdate': '0.05'},
    'linear-half-2hz': {'RGBD/LinearUpdate': '0.05', 'Rtabmap/DetectionRate': '2'},
}
# Preserve the graph keyframe policy. RTAB-Map can assemble fresh observations
# rejected as graph nodes via the temporary, source-stamped local grid (id 0).
MAP_UPDATE_PROFILES['linear-half-2hz-latest'] = {
    **MAP_UPDATE_PROFILES['linear-half-2hz'], 'map_always_update': True,
}


def map_config_for(profile):
    config = yaml.safe_load(MAP_CONFIG)
    config['/**']['ros__parameters'].update(MAP_UPDATE_PROFILES[profile])
    return config


def runtime_environment(runtime):
    prefix = runtime/'opt/ros/humble'
    locations = {'AMENT_PREFIX_PATH': (prefix,),
                 'LD_LIBRARY_PATH': (prefix/'lib', prefix/'lib/x86_64-linux-gnu',
                                     runtime/'usr/lib/x86_64-linux-gnu'),
                 'PYTHONPATH': (prefix/'lib/python3.10/site-packages',
                                prefix/'local/lib/python3.10/dist-packages')}
    return {key: ':'.join([*map(str, paths), os.environ.get(key, '')]).rstrip(':')
            for key, paths in locations.items()}


def mapping_jobs(out, snapshot, *, rtab_tf_topic=LIVE_TF):
    rtab_tf_remap = ('-r', f'/tf:={rtab_tf_topic}', '-r', f'/tf_static:={LIVE_TF_STATIC}')
    commands = {
        'stage3_observer': [sys.executable, HERE/'b0_live_runner_observer.py',
                            out/'stage3_observer/cloud_samples.npz', '--ros-args', *PRIVATE_TF],
        'stage3_inputs': [sys.executable, HERE/'cloud_inputs.py', '--scene', snapshot/'robot.scn',
                          '--provisional-odom', '--ros-args', *PRIVATE_TF],
        'rtabmap': ['ros2', 'run', 'rtabmap_slam', 'rtabmap',
                    '--ros-args', '-r', '__ns:=/stage3/map', *rtab_tf_remap,
                    '-p', 'use_sim_time:=true', '-p', 'frame_id:=stage3_base_link',
                    '-p', 'map_frame_id:=stage3_map', '-p', 'subscribe_stereo:=true',
                    '-p', 'subscribe_depth:=false', '-p', 'subscribe_odom:=true',
                    '-p', 'approx_sync:=false', '-p', 'publish_tf:=true',
                    '-p', f'database_path:={out/"rtabmap.db"}',
                    '--params-file', snapshot/'rtabmap.yaml',
                    '-r', 'odom:=/stage3/provisional/odometry',
                    *[item for key in STEREO for item in ('-r', f'{key}:=/stage3/stereo/{key}')]],
    }
    return {key: list(map(str, value)) for key, value in commands.items()}


def sample_resources(path, processes, stop):
    if not path.parent.is_dir():
        return
    psutil.cpu_times_percent()
    with path.open('x', buffering=1) as log:
        while not stop.is_set():
            result = {}
            for key, child in list(processes):
                try:
                    root = psutil.Process(child.pid)
                    group = [root, *root.children(recursive=True)]
                    rss = cpu = 0
                    for proc in group:
                        with proc.oneshot():
                            mem, cpu_t = proc.memory_info(), proc.cpu_times()
                        rss += mem.rss
                        cpu += cpu_t.user+cpu_t.system
                    result[key] = {'rss_bytes': rss, 'cpu_s': cpu}
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            host = psutil.cpu_times_percent()
            log.write(json.dumps({'wall_monotonic_s': time.monotonic(), 'host_cpu_busy_percent': 100-host.idle,
                                  'available_memory_bytes': psutil.virtual_memory().available,
                                  'process_tree_samples': result})+'\n')
            stop.wait(1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=232)
    ap.add_argument('--sequence', type=int, required=True)
    ap.add_argument('--runtime', type=Path, default=RUNTIME)
    ap.add_argument('--map-update-profile', choices=tuple(MAP_UPDATE_PROFILES), default='default',
                    help='optional B0 motion-gate benchmark; does not change estimation or control')
    ap.add_argument('--display-hz', type=int, default=20, choices=range(1, 61), metavar='1–60',
                    help='window presentation cap; does not change sensor or physics rates')
    ap.add_argument('--trace-graphics', action='store_true',
                    help='record graphics timings and paired stereo publication times in run.log')
    loop_routes = tuple(LOOP_ROUTES)
    ap.add_argument('--route', choices=('bench', *loop_routes), default='bench',
                    help='opt-in route that returns to a prior box-corner view')
    ap.add_argument('--crate-texture-control', action='store_true',
                    help='loop routes only: add fixed surface texture as a positive-control diagnostic')
    args = ap.parse_args()
    if args.domain not in range(1,233) or args.domain in (73, 84, 217, 229, 230, 231):
        ap.error('use an unused isolated ROS domain')
    if args.sequence not in range(1,100):
        ap.error('sequence must be 1–99')
    if args.crate_texture_control and args.route not in loop_routes:
        ap.error('--crate-texture-control requires a box-corner revisit route')
    prefix = 'B0_svin2_live_rtabmap' if args.route == 'bench' else 'B0_svin2_live_loop'
    out = EVIDENCE/f'{prefix}_{args.sequence:02d}'
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('use a new sequence rather than overwrite past evidence')
    runtime=args.runtime.resolve()
    if not (runtime/'opt/ros/humble/lib/rtabmap_slam/rtabmap').is_file():
        ap.error('the same versioned RTAB-Map runtime used for local replay is required')

    src=SOURCE.read_text()
    old="    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    if src.count(old)!=1:
        raise RuntimeError('comparison runner output contract changed')
    runner=ModuleType('_stage3_b0_live_runner')
    runner.__file__=str(SOURCE)
    runner.__dict__['STAGE3_OUTPUT']=out
    exec(compile(src.replace(old,'    out=STAGE3_OUTPUT'),str(SOURCE),'exec'),runner.__dict__)
    snapshot_original, spawn_original = runner.config_snapshot, runner.spawn
    graphics_env = {'STAGE1_SPECTATOR_HZ': str(args.display_hz)}
    if args.trace_graphics:
        graphics_env.update(STAGE1_GRAPHICS_TIMING='1', STAGE1_STEREO_TRACE='1')
    stop=threading.Event()
    monitor=None

    def snapshot(result, opts):
        scene, assets, directory = snapshot_original(result, opts)
        (directory/'rtabmap.yaml').write_text(yaml.safe_dump(map_config_for(args.map_update_profile)))
        (directory/'map_update_profile.txt').write_text(args.map_update_profile+'\n')
        (directory/'graphics_env.json').write_text(json.dumps(graphics_env, indent=2)+'\n')
        (directory/'route.txt').write_text(args.route+'\n')
        (directory/'crate_texture_control.txt').write_text(str(args.crate_texture_control).lower()+'\n')
        if args.route in loop_routes:
            for name in ('loop_survey_reference.py', 'contour_survey_reference.py'):
                shutil.copy2(HERE/name, directory/name)
            if args.crate_texture_control:
                add_crate_texture(scene, directory)
        for name in ('run_b0_live_rtabmap.py','b0_live_runner_observer.py'):
            shutil.copy2(HERE/name,directory/name)
        if (runtime.parent/'versions.tsv').is_file():
            shutil.copy2(runtime.parent/'versions.tsv',directory/'rtabmap_versions.tsv')
        (result/'stage3_observer').mkdir()
        (directory/'rtabmap_commands.json').write_text(json.dumps(mapping_jobs(result,directory),indent=2)+'\n')
        return scene,assets,directory

    def spawn(log, processes, label, argv, env=None):
        nonlocal monitor
        if label == 'pilot' and args.route in loop_routes:
            if Path(argv[1]).resolve() != PHASE2/'pilot.py':
                raise RuntimeError('comparison runner pilot contract changed')
            argv = [argv[0], HERE/'loop_survey_reference.py', *argv[2:]]
            env = {**(env or {}), 'STAGE3_LOOP_SURVEY': '1', 'STAGE3_CONTOUR_SURVEY': '1',
                   'STAGE3_LOOP_ROUTE': args.route}
        if label=='stonefish':
            for name, command in mapping_jobs(out,out/'config_snapshot').items():
                spawn_original(log,processes,name,command,runtime_environment(runtime))
            print(f'Live B0 map and observer processes started at {out}; starting Stonefish',flush=True)
            env = {**(env or {}), **graphics_env}
        # The recorder needs the custom RTAB-Map message types; the original
        # controller and estimator intentionally keep their existing library paths.
        if label=='bag':
            env={**runtime_environment(runtime),**(env or {})}
        if label=='svin2':
            argv=wait_camera_wrap(argv, ROOT)
        p=spawn_original(log,processes,label,argv,env)
        if label=='stonefish':
            monitor=threading.Thread(target=sample_resources,args=(out/'resources.jsonl',processes,stop),daemon=True)
            monitor.start()
        return p

    runner.config_snapshot,runner.spawn=snapshot,spawn
    runner.TOPICS.extend(DERIVED)
    if args.route in loop_routes:
        runner.TOPICS.extend('/inspection/contact/'+item for item in CONTACTS)
    if os.environ.get('B0_BASELINE_ESTIMATOR') != '1':
        optimized_native = ROOT/'.local/okvis-optimized/install/lib/okvis_ros/okvis_node'
        if optimized_native.is_file():
            runner.NATIVE = optimized_native
    sys.argv=[str(SOURCE),'B0','svin2',str(args.sequence),'--domain',str(args.domain),*PROFILE]
    try:
        return runner.main()
    finally:
        stop.set()
        if monitor is not None:
            monitor.join(timeout=2.)


if __name__=='__main__':
    raise SystemExit(main())
