"""Measure concurrent native B0 stereo-to-Nav2 replay under verified Linux caps."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time

import yaml

from run_b0_costmap_replay import COSTMAP, FRAME, cell, path_contacts, planner_config, ns
from run_b0_live_rtabmap import LIVE_TF, LIVE_TF_STATIC, RUNTIME, mapping_jobs
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, PLAY_TOPICS, config_for, metadata_counts, source_counts, stop

CGROUP = Path('/sys/fs/cgroup')
GRID = '/stage3/map/octomap_grid'
RECORD = ('/clock', '/stage3/stereo/left/camera_info', '/stage3/stereo/right/camera_info',
          '/stage3/provisional/odometry', '/stage3/map/info', OCTOMAP_3D_TOPIC, GRID,
          LIVE_TF, LIVE_TF_STATIC, COSTMAP)
START, GOAL = (0., 0.), (2.5, 0.)
DYNAMIC_SOURCE = 'B0_svin2_live_dynamic_02'
DYNAMIC_START, DYNAMIC_GOAL = (.70, 0.), (1.60, 0.)
DYNAMIC_OFFSETS = (('before',3_000_000_000),('after',19_000_000_000))


def read_counters(path=CGROUP):
    names = ('cpu.max', 'cpu.stat', 'memory.max', 'memory.swap.max',
             'memory.current', 'memory.peak', 'memory.events', 'cpuset.cpus.effective')
    return {name: (path/name).read_text().strip() for name in names}


def verify_caps(profile, counters):
    quota, period = counters['cpu.max'].split()
    if (quota == 'max' or int(quota) != profile['cpu_cores']*int(period)
            or int(counters['memory.max']) != profile['memory_gib']*1024**3
            or counters['memory.swap.max'] != '0'):
        raise ValueError('effective cgroup CPU/memory/swap limits do not match the requested profile')


def costmap_state(msg, resolution):
    m = msg.metadata
    p, q = m.origin.position, m.origin.orientation
    if (msg.header.frame_id != FRAME or not math.isclose(m.resolution,resolution,abs_tol=1e-6)
            or m.size_x*m.size_y != len(msg.data) or not msg.data
            or abs(q.x)+abs(q.y)+abs(q.z)+abs(q.w-1) > 1e-6):
        raise ValueError('unexpected native costmap geometry')
    values = tuple(msg.data)
    shape = [m.size_x,m.size_y]
    observed = {(round((p.x+resolution*(i%m.size_x+.5))*1e6),
                 round((p.y+resolution*(i//m.size_x+.5))*1e6)): v
                for i,v in enumerate(values) if v!=255}
    return dict(shape=shape,origin=[p.x,p.y],resolution=float(m.resolution)),values,observed


def run(source, out, profile_path, domain, *, dynamic=False):
    import rclpy
    from action_msgs.msg import GoalStatus
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.msg import Costmap
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    profile = yaml.safe_load(profile_path.read_text())
    boot = read_counters()
    verify_caps(profile,boot)
    if dynamic:
        provenance = json.loads((source/'summary.json').read_text())
        if (source.name!=DYNAMIC_SOURCE or provenance.get('case')!='B0'
                or provenance.get('feedback_source')!='svin2'
                or not all(provenance.get(k) is True for k in ('completed','capture_complete','trial_run_completed'))):
            raise ValueError('expected the frozen completed estimate-fed dynamic B0 recording')
        counts = metadata_counts(source/'raw/metadata.yaml')
    else:
        counts = source_counts(source)
    if not all(counts.get(topic,0) for topic in PLAY_TOPICS):
        raise ValueError('frozen B0 input is incomplete')
    events = [json.loads(line) for line in (source/'pilot.jsonl').read_text().splitlines()]
    lo,hi = (next(r['source_ns'] for r in events if r['event']==name)
             for name in ('task_started','task_finished'))
    requests = [(name,lo+offset) for name,offset in DYNAMIC_OFFSETS] if dynamic else [('plan',hi)]
    start,goal = (DYNAMIC_START,DYNAMIC_GOAL) if dynamic else (START,GOAL)
    res = profile['resolution_m']
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('ROS_DISCOVERY_SERVER',None)
    os.environ.pop('FASTDDS_DEFAULT_PROFILES_FILE',None)
    snap = out/'config_snapshot'
    snap.mkdir()
    for name in ('robot.scn','condition.yaml','fastdds.xml'):
        shutil.copy2(source/'config_snapshot'/name,snap/name)
    shutil.copy2(profile_path,snap/'profile.yaml')
    shutil.copy2(source/'raw/metadata.yaml',snap/'source_metadata.yaml')
    shutil.copy2(RUNTIME.parent/'versions.tsv',snap/'rtabmap_versions.tsv')
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(snap/'fastdds.xml')
    cfg = config_for('default',octomap_raytrace=True)
    cfg['/**']['ros__parameters'].update({'Grid/CellSize': str(res), **profile['rtabmap']})
    (snap/'rtabmap.yaml').write_text(yaml.safe_dump(cfg))
    nav = planner_config('smac2d')
    nav['global_costmap']['global_costmap']['ros__parameters']['resolution'] = res
    (snap/'nav2.yaml').write_text(yaml.safe_dump(nav))
    commands = mapping_jobs(out,snap)
    commands.pop('stage3_observer')
    commands['planner'] = ['ros2','run','nav2_planner','planner_server','--ros-args',
                           '--params-file',str(snap/'nav2.yaml'),
                           '-r',f'/tf:={LIVE_TF}','-r',f'/tf_static:={LIVE_TF_STATIC}']
    commands['recorder'] = ['ros2','bag','record','-s','sqlite3','-o',str(out/'derived'),*RECORD]
    commands['player'] = ['ros2','bag','play',str(source/'raw'),'--rate','1.0',
                          '--disable-keyboard-controls','--topics',*PLAY_TOPICS]
    report = dict(source=str(source), profile=profile, commands=commands, task_ns=[lo,hi],
                  cap_initial=boot, scope=f'{"dynamic" if dynamic else "static"} B0 estimate-only replay, not live qualification',
                  feedback_source='svin2',actuator_authority=False,requests={},
                  completed=False, rate_floor_met=False, phase35_release=False)
    rclpy.init(args=[])
    node = rclpy.create_node('stage3_capped_probe')
    processes = {}
    map_events = []
    cpumem = []
    last_grid = None
    terrain = None
    clock = None
    cost_stamp = None
    saw_grid = False
    wall = {}

    def on_clock(msg):
        nonlocal clock
        clock = ns(msg.clock)
        now = time.monotonic()
        if clock>=lo:
            wall.setdefault('task_start',now)
        if clock>=hi:
            wall.setdefault('task_finish',now)

    def on_costmap(msg):
        nonlocal terrain,last_grid,cost_stamp
        detail,values,states = costmap_state(msg,res)
        changed = states != last_grid
        last_grid = states
        terrain = detail,values
        cost_stamp = ns(msg.header.stamp)
        map_events.append(dict(tick_ns=ns(msg.header.stamp), replay_clock_ns=clock, changed=changed,
                               observed_cells=len(states),occupied_or_inscribed=sum(v>=253 for v in states.values())))

    def on_grid(msg):
        nonlocal saw_grid
        saw_grid = saw_grid or (msg.header.frame_id==FRAME and any(v>=0 for v in msg.data))

    latch = QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Clock,'/clock',on_clock,qos_profile_sensor_data)
    node.create_subscription(Costmap,COSTMAP,on_costmap,latch)
    node.create_subscription(OccupancyGrid,GRID,on_grid,latch)

    def wait(future,timeout):
        rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('service or action timed out')
        return future.result()

    try:
        with ExitStack() as stack:
            for name in ('stage3_inputs','rtabmap','recorder','planner'):
                log = stack.enter_context((out/f'{name}.log').open('x',buffering=1))
                print(shlex.join(commands[name]), file=log)
                processes[name] = subprocess.Popen(commands[name],stdin=subprocess.DEVNULL,stdout=log,
                                                    stderr=subprocess.STDOUT,start_new_session=True)
            lifecycle = node.create_client(ChangeState,'/planner_server/change_state')
            if not lifecycle.wait_for_service(timeout_sec=10.):
                raise RuntimeError('planner lifecycle absent')
            msg = ChangeState.Request()
            msg.transition.id = Transition.TRANSITION_CONFIGURE
            if not wait(lifecycle.call_async(msg),8.).success:
                raise RuntimeError('planner configure rejected')
            time.sleep(2)
            log = stack.enter_context((out/'player.log').open('x',buffering=1))
            print(shlex.join(commands['player']), file=log)
            processes['player'] = subprocess.Popen(commands['player'],stdin=subprocess.DEVNULL,stdout=log,
                                                    stderr=subprocess.STDOUT,start_new_session=True)
            msg = ChangeState.Request()
            msg.transition.id = Transition.TRANSITION_ACTIVATE
            if not wait(lifecycle.call_async(msg),14.).success:
                raise RuntimeError('planner activate rejected')
            client = ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
            now = deadline = time.monotonic()
            deadline += (hi-lo)/1e9 + 35.
            next_sample = now
            while processes['player'].poll() is None:
                if time.monotonic()>deadline or any(p.poll() is not None for k,p in processes.items() if k!='player'):
                    raise RuntimeError('node exited or playback timed out')
                rclpy.spin_once(node,timeout_sec=.1)
                if time.monotonic()>=next_sample:
                    cpumem.append(dict(monotonic_s=time.monotonic(),tick_ns=clock,**read_counters()))
                    next_sample += 1.
                if (clock is None or not saw_grid or terrain is None or not last_grid
                        or len(report['requests']) >= len(requests)):
                    continue
                name,target = requests[len(report['requests'])]
                if clock<target:
                    continue
                if not client.wait_for_server(timeout_sec=3.):
                    raise RuntimeError('planning action absent')
                cmd = ComputePathToPose.Goal()
                for pose,point in ((cmd.start,start),(cmd.goal,goal)):
                    pose.header.frame_id = FRAME
                    pose.pose.position.x,pose.pose.position.y = point
                    pose.pose.orientation.w = 1.
                cmd.use_start,cmd.planner_id = True,'GridBased'
                request_terrain = terrain
                request_ns,initial_cost_stamp = clock,cost_stamp
                handle = wait(client.send_goal_async(cmd),4.)
                result = wait(handle.get_result_async(),5.) if handle.accepted else None
                path = result.result.path if result else None
                points = [(m.pose.position.x,m.pose.position.y) for m in path.poses] if path else []
                checks = [path_contacts(*grid,points) for grid in (request_terrain,terrain)]
                valid = bool(result and result.status==GoalStatus.STATUS_SUCCEEDED and points
                             and path.header.frame_id==FRAME and not any(x['count'] for x in checks))
                request = dict(action_status=int(result.status) if result else None, path=points,
                               recommendation='DISPLAY_PATH' if valid else 'STOP',
                               start_cost=cell(*request_terrain,start),goal_cost=cell(*request_terrain,goal))
                if dynamic:
                    request.update(request_source_ns=request_ns,costmap_stamp_ns=initial_cost_stamp,
                                   start=start,goal=goal,action_accepted=handle.accepted,grid_checks=checks,
                                   central_crossing_costs=[cell(*request_terrain,(x,.05))
                                                           for x in (1.72,1.82,1.92,2.02,2.12)])
                else:
                    report['plan'] = request
                report['requests'][name] = request
                file = f'costmap_{name}.json' if dynamic else 'plan_costmap.json'
                (out/file).write_text(json.dumps(dict(grid=request_terrain[0],values=request_terrain[1]))+'\n')
            if not saw_grid:
                report['plan'] = dict(action_status=None,path=[],recommendation='STOP',reason='no observed OctoMap projection')
                raise RuntimeError('native mapper did not publish an observed projection')
            if processes['player'].returncode or len(report['requests'])!=len(requests):
                raise RuntimeError('recording ended without a completed query')
            graph = dict(node.get_topic_names_and_types())
            if any('cmd_vel' in t or 'thruster' in t or t in ('/ground_truth','/bluerov2/odometry') for t in graph):
                raise RuntimeError('control or ground truth topic in shadow graph')
            report['topic_graph'] = graph
    except (OSError,ValueError,RuntimeError,subprocess.SubprocessError,KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
    finally:
        order = ('player','planner','rtabmap','stage3_inputs','recorder')
        report['process_exit'] = {name: stop(processes[name]) for name in order if name in processes}
        report['cap_final'] = read_counters()
        report['peak_sampled_bytes'] = max((int(x['memory.current']) for x in cpumem),default=0)
        (out/'cgroup_samples.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in cpumem))
        bag = out/'derived/metadata.yaml'
        report['recorded'] = metadata_counts(bag) if bag.is_file() else {}
        changed = sum(row['changed'] and lo<=row['tick_ns']<=hi for row in map_events)
        wall_s = wall['task_finish']-wall['task_start'] if len(wall)==2 else 0.
        source_s = (hi-lo)/1e9
        report.update(costmap_events=map_events, changed_costmap_count=changed,
                      changed_costmap_hz_source=changed/source_s,wall_task_s=wall_s,
                      changed_costmap_hz_wall=changed/wall_s if wall_s>0 else None)
        report['completed'] = ('error' not in report and len(report['requests'])==len(requests) and changed>1 and wall_s>0
                               and all(c==0 for c in report['process_exit'].values())
                               and all(report['recorded'].get(t,0)>0 for t in RECORD))
        report['rate_floor_met'] = bool(report['completed'] and
                                        min(report['changed_costmap_hz_source'],report['changed_costmap_hz_wall'])
                                        >=profile['minimum_hz'])
        (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()
    return report['completed']


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source',type=Path)
    cli.add_argument('output',type=Path,help='existing directory mounted writable from the host')
    cli.add_argument('profile',type=Path)
    cli.add_argument('--domain',type=int,required=True)
    cli.add_argument('--dynamic',action='store_true',help='two fixed source-time queries on the frozen dynamic B0 recording')
    args = cli.parse_args()
    if not 1<=args.domain<=232 or args.domain in (73,84,217,229,230,231,232):
        cli.error('provide a private stage 3 domain')
    if not args.output.is_dir() or any(args.output.iterdir()):
        cli.error('provide an empty evidence output directory')
    return 0 if run(args.source.resolve(),args.output.resolve(),args.profile.resolve(),args.domain,dynamic=args.dynamic) else 1


if __name__ == '__main__':
    raise SystemExit(main())
