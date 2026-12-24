"""Live B0 moving-obstacle test through estimated RTAB-Map and native Nav2."""

import argparse
import copy
import json
import math
import os
import shutil
import sys
from types import ModuleType
from xml.etree import ElementTree as ET

import yaml

from run_b0_contour_survey import PROFILE, ROOT, SOURCE
from run_b0_costmap_replay import COSTMAP, planner_config
from run_b0_live_rtabmap import (
    DERIVED, HERE, LIVE_TF, LIVE_TF_STATIC, RUNTIME, map_config_for, mapping_jobs,
    runtime_environment,
)


OBSTACLE_TRUTH = '/stage3/evaluation/moving_obstacle'
CROSSING = ((0., -3.15, -1.28, 2.5), (12., -3.15, -1.28, 2.5),
            (19., -3.15, 0.05, 2.5))


def crossing_keys():
    """Default crossing, or B0_MOVING_CROSSING='x,y0,y1,t1,t2' (world frame, z=2.5)."""
    spec = os.environ.get('B0_MOVING_CROSSING')
    if not spec:
        return CROSSING
    x, y0, y1, t1, t2 = (float(v) for v in spec.split(','))
    if not 0.0 <= t1 < t2:
        raise ValueError('B0_MOVING_CROSSING needs 0 <= t1 < t2')
    return ((0., x, y0, 2.5), (t1, x, y0, 2.5), (t2, x, y1, 2.5))


def change_trajectory(scene):
    """Change only the existing on-state trajectory and add a recording topic."""
    crossing = crossing_keys()
    world = ET.parse(scene)
    obstacle = world.find("animated[@name='moving_obstacle']")
    on = ET.parse(ROOT/'stage1/scenes/obstacle_on.xml').getroot()
    if obstacle is None or obstacle.attrib != on.attrib:
        raise ValueError('stage one animated obstacle fixture is missing or changed')
    original = obstacle.find('trajectory')
    traj = on.find('trajectory')
    if original is None or traj is None or len(traj) != len(crossing):
        raise ValueError('animated obstacle trajectory schema changed')
    if any(ET.tostring(obstacle.find(tag)) != ET.tostring(on.find(tag))
           for tag in ('dimensions', 'origin', 'material', 'look')):
        raise ValueError('refusing to change the obstacle physical structure')
    copied = copy.deepcopy(traj)
    for key, (tick, *xyz) in zip(copied, crossing):
        key.set('time', str(tick))
        key.set('xyz', ' '.join(map(str, xyz)))
    obstacle.remove(original)
    obstacle.append(copied)
    # The active 1.6 ROS2ScenarioParser ParseAnimated non-manual branch
    # publishes trajectory state for post-run scoring. No consumer uses it live.
    ET.SubElement(obstacle, 'ros_publisher', {'topic': OBSTACLE_TRUTH})
    world.write(scene, encoding='utf-8', xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sequence', type=int, required=True)
    parser.add_argument('--domain', type=int, default=213)
    parser.add_argument('--goal-x', type=float, default=2.67,
                        help='display-only goal x in the local stage3 map')
    parser.add_argument('--quarter-cell', action='store_true',
                        help='try the capped NX diagnostic 0.025 m motion gate in a live B0 run')
    args = parser.parse_args()
    if (not 1 <= args.sequence <= 99 or args.domain not in (213, 214)
            or not math.isfinite(args.goal_x) or not .70 < args.goal_x <= 3.):
        parser.error('use an isolated dynamic-trial domain and a fresh sequence')
    out = ROOT/'evidence/phase3'/f'B0_svin2_live_dynamic_{args.sequence:02d}'
    declaration = "    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    src = SOURCE.read_text()
    if src.count(declaration) != 1:
        raise ValueError('comparison runner output contract changed')
    runner = ModuleType('_stage3_dynamic_trial')
    runner.__file__ = str(SOURCE)
    runner.STAGE3_OUTPUT = out
    exec(compile(src.replace(declaration, '    out=STAGE3_OUTPUT'), str(SOURCE), 'exec'), runner.__dict__)
    config_original, spawn_original = runner.config_snapshot, runner.spawn

    def snapshot(result, opts):
        scene, assets, directory = config_original(result, opts)
        change_trajectory(scene)
        condition = directory/'condition.yaml'
        params = yaml.safe_load(condition.read_text())
        params['features']['moving_obstacle'] = True
        condition.write_text(yaml.safe_dump(params, sort_keys=False, allow_unicode=True))
        config = map_config_for('linear-half-2hz')
        proposed = config['/**']['ros__parameters']
        proposed['Grid/RayTracing'] = 'true'
        if args.quarter_cell:
            proposed['RGBD/LinearUpdate'] = '0.025'
        (directory/'rtabmap.yaml').write_text(yaml.safe_dump(config))
        (directory/'nav2_dynamic.yaml').write_text(yaml.safe_dump(planner_config('smac2d')))
        (directory/'dynamic_probe.json').write_text(json.dumps(dict(
            goal_x=args.goal_x, crossing_ned=CROSSING, quarter_cell=args.quarter_cell))+'\n')
        (result/'stage3_observer').mkdir()
        for filename in (HERE/'run_b0_dynamic_trial.py', HERE/'probe_b0_dynamic_nav2.py',
                         ROOT/'stage1/scenes/obstacle_on.xml'):
            shutil.copy2(filename, directory/filename.name)
        return scene, assets, directory

    def spawn(log, processes, name, argv, env=None):
        if name == 'bag':
            env = {**runtime_environment(RUNTIME), **(env or {})}
        if name == 'stonefish':
            directory = out/'config_snapshot'
            for job, command in mapping_jobs(out, directory).items():
                spawn_original(log, processes, job, command, runtime_environment(RUNTIME))
            planner = ['ros2', 'run', 'nav2_planner', 'planner_server', '--ros-args',
                       '--params-file', str(directory/'nav2_dynamic.yaml'),
                       '-r', f'/tf:={LIVE_TF}', '-r', f'/tf_static:={LIVE_TF_STATIC}']
            spawn_original(log, processes, 'nav2', planner)
            spawn_original(log, processes, 'nav2_observer',
                           [sys.executable, str(HERE/'probe_b0_dynamic_nav2.py'), str(out),
                            '--goal-x', str(args.goal_x)])
        return spawn_original(log, processes, name, argv, env)

    runner.config_snapshot, runner.spawn = snapshot, spawn
    runner.TOPICS.extend((*DERIVED, '/stage3/map/octomap_full', COSTMAP, '/plan', OBSTACLE_TRUTH))
    sys.argv = [str(SOURCE), 'B0', 'svin2', str(args.sequence), '--domain', str(args.domain), *PROFILE]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
