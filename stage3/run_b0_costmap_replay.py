"""Display-only Nav2 planning against a recorded B0 OctoMap projection."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import time

import yaml


MAP = '/stage3/map/octomap_grid'
TF = '/stage3/live_tf'
COSTMAP = '/global_costmap/costmap_raw'
TOPICS = ('/clock', MAP, TF)
FRAME = 'stage3_map'
ALLOWED_TF = {('stage3_map', 'stage3_odom'), ('stage3_odom', 'stage3_base_link')}
SHADOW_MAP = '/stage3/shadow/octomap_grid'
SHADOW_TF = '/stage3/shadow/tf'
SHADOW_FRAME = 'stage3_odom'
SHADOW_EDGES = {('stage3_odom','stage3_base_link')}
PARAMS = Path(__file__).with_name('b0_costmap_replay.yaml')


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def snapshot(msg, costmap=False, *, frame=FRAME):
    geom = msg.metadata if costmap else msg.info
    w, h = (geom.size_x, geom.size_y) if costmap else (geom.width, geom.height)
    if msg.header.frame_id != frame or w*h == 0 or not math.isclose(geom.resolution, .1, abs_tol=1e-6):
        raise ValueError(f'expected a nonempty {frame} grid at 0.1 m')
    p, q = geom.origin.position, geom.origin.orientation
    if any(abs(x) > 1e-8 for x in (q.x, q.y, q.z, q.w-1.)):
        raise ValueError('non-axis-aligned grid cannot be evaluated by this replay')
    values = tuple(msg.data)
    if len(values) != w*h:
        raise ValueError('invalid grid dimensions')
    observed = {}
    for i, value in enumerate(values):
        if value == (255 if costmap else -1):
            continue
        # Use the world centre, quantized well below a cell. Rounding to
        # whole cells aliases neighbours when centres are at half-cell offsets.
        ix = round((p.x+geom.resolution*(i%w+.5))*1_000_000)
        iy = round((p.y+geom.resolution*(i//w+.5))*1_000_000)
        observed[ix, iy] = value
    detail = dict(frame=frame, shape=[w,h], origin=[p.x,p.y], resolution=geom.resolution,
                  observed_cells=len(observed), unknown_cells=w*h-len(observed),
                  occupied_cells=sum(v >= (253 if costmap else 100) for v in observed.values()))
    return detail, observed, values


def cell(detail, values, point):
    w,h = detail['shape']
    ox,oy = detail['origin']
    dx, dy = point[0]-ox, point[1]-oy
    res = detail['resolution']
    x,y = math.floor(dx/res),math.floor(dy/res)
    if not 0 <= x < w or not 0 <= y < h:
        return None
    return values[y*w+x]


def path_clear(detail, values, points):
    return bool(points) and not path_contacts(detail,values,points)['count']


def path_contacts(detail,values,points):
    contacts = {}
    first = None
    for index,(a,b) in enumerate(zip(points, points[1:]+points[-1:])):
        steps = max(1, math.ceil(math.dist(a,b)/(detail['resolution']/4)))
        for i in range(steps+1):
            p = tuple(x+(y-x)*i/steps for x,y in zip(a,b))
            value = cell(detail,values,p)
            if value is None or value >= 253:
                label = 'outside' if value is None else str(value)
                contacts[label] = contacts.get(label,0)+1
                if first is None:
                    first = dict(segment=index,point=p,cost=value)
    return dict(count=sum(contacts.values()),cost_counts=contacts,first=first)


def components(detail,values):
    w,h = detail['shape']
    remaining = {i for i,value in enumerate(values) if value < 253}
    while remaining:
        pending = [remaining.pop()]
        visited = []
        while pending:
            i = pending.pop()
            visited.append(i)
            x,y = i%w,i//w
            for j in (i-1 if x else -1, i+1 if x+1 < w else -1,
                      i-w if y else -1, i+w if y+1 < h else -1):
                if j in remaining:
                    remaining.remove(j)
                    pending.append(j)
        yield visited


def traversable_components(detail, values):
    """Observed, sub-inscribed cells only, using conservative 4-connectivity."""
    sizes = [len(group) for group in components(detail,values)]
    return dict(traversable_cells=sum(sizes), components=len(sizes), largest_component_cells=max(sizes,default=0))


def positive_probe(detail,values,near):
    """Choose a labelled wiring test inside an actual observed component."""
    w,h = detail['shape']
    ox,oy = detail['origin']
    res = detail['resolution']
    members = set(max(components(detail,values),key=len,default=[]))
    interior = [i for i in members if 0 < i%w < w-1 and 0 < i//w < h-1
                and all(j in members for j in (i-1,i+1,i-w,i+w))]
    if len(interior) < 2:
        raise ValueError('no component with two observed interior probe cells')
    # Humble NavFn rounds map indices. Costmap indexing uses floor. A quarter
    # cell is strictly inside the same observed cell under both conventions.
    options = [(ox+(i%w+.25)*res,oy+(i//w+.25)*res) for i in interior]
    start = min(options,key=lambda p:(math.dist(p,near),p))
    candidates = [p for p in options if p!=start]
    goal = max(candidates,key=lambda p:(not path_clear(detail,values,[start,p]),math.dist(start,p),p))
    return start,goal


def window_stats(rows, start, stop, stamp):
    chosen = [r for r in rows if start <= r[stamp] <= stop]
    count = sum(r['content_changed'] for r in chosen)
    return dict(messages=len(chosen), content_changes=count, content_hz=count/((stop-start)/1e9))


def planner_config(algorithm, *, guarded_shadow=False):
    config = yaml.safe_load(PARAMS.read_text())
    if algorithm == 'smac2d':
        config['planner_server']['ros__parameters']['GridBased'] = {
            'plugin':'nav2_smac_planner/SmacPlanner2D','tolerance':0.,'allow_unknown':False,
            'downsample_costmap':False,'smoother':{'max_iterations':0},
        }
    if guarded_shadow:
        costmap = config['global_costmap']['global_costmap']['ros__parameters']
        costmap['global_frame'] = SHADOW_FRAME
        costmap['octomap_projection']['map_topic'] = SHADOW_MAP
    return config


def source_contract(source, *, guarded_shadow=False):
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    bag = source/'derived'
    metadata = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    topics = {r['topic_metadata']['name']:r['message_count'] for r in metadata['topics_with_message_count']}
    manifest = json.loads((source/'run_metadata.json').read_text())
    tf_topic = SHADOW_TF if guarded_shadow else TF
    topics_to_require = ('/clock',SHADOW_MAP,SHADOW_TF) if guarded_shadow else TOPICS
    if (not manifest.get('completed') or not Path(manifest.get('source','')).name.startswith('B0_svin2_')
            or not all(topics.get(t,0) for t in topics_to_require)):
        raise ValueError('requires a complete B0 derived replay with the stage3 TF namespace')
    if guarded_shadow and (not manifest.get('guarded_shadow') or manifest.get('frame')!=SHADOW_FRAME
                           or manifest.get('map_topic')!=SHADOW_MAP or manifest.get('tf_topic')!=SHADOW_TF
                           or set(topics)!=set(topics_to_require)):
        raise ValueError('expected an isolated guarded local-odom projection')
    seen = set()
    for name in metadata['relative_file_paths']:
        db_path = bag/name
        with sqlite3.connect(db_path.resolve().as_uri()+'?mode=ro',uri=True) as db:
            for (binary,) in db.execute('SELECT data FROM messages JOIN topics ON messages.topic_id = topics.id '
                                        'WHERE topics.name = ?', (tf_topic,)):
                msg = deserialize_message(binary,TFMessage)
                seen.update((t.header.frame_id,t.child_frame_id) for t in msg.transforms)
    if seen != (SHADOW_EDGES if guarded_shadow else ALLOWED_TF):
        raise ValueError(f'unexpected estimate TF graph {seen}')
    events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
    names = ('task_started','task_finished')
    task = tuple(next(r['source_ns'] for r in events if r['event']==event) for event in names)
    if task[1] <= task[0]:
        raise ValueError('invalid source task interval')
    return bag,task


def replay(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.msg import Costmap
    from nav_msgs.msg import OccupancyGrid
    from rosgraph_msgs.msg import Clock
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

    shadow = getattr(args,'guarded_shadow',False)
    map_topic, tf_topic, frame = (SHADOW_MAP,SHADOW_TF,SHADOW_FRAME) if shadow else (MAP,TF,FRAME)
    play_topics = ('/clock',map_topic,tf_topic)
    bag,task = source_contract(args.source,guarded_shadow=shadow)
    out = args.output
    out.mkdir()
    (out/PARAMS.name).write_text(yaml.safe_dump(planner_config(args.planner,guarded_shadow=shadow)))
    shutil.copyfile(bag/'metadata.yaml',out/'source_metadata.yaml')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(out/'roslogs'))
    for key in ('ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key,None)
    rclpy.init(args=[])
    node = rclpy.create_node('stage3_b0_costmap_probe')
    deadline = time.monotonic()+1.5
    while time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.1)
    if set(node.get_node_names()) != {node.get_name()}:
        node.destroy_node()
        rclpy.shutdown()
        raise RuntimeError('expected a clean localhost ROS domain')
    planner = ['ros2','run','nav2_planner','planner_server','--ros-args','--params-file',str(out/PARAMS.name)]
    player = ['ros2','bag','play',str(bag),'--rate','1.0','--disable-keyboard-controls',
              '--topics',*play_topics,'--remap',f'{tf_topic}:=/tf']
    report = dict(source=str(args.source),domain=args.domain,feedback_source='svin2',
                  truth_role='excluded from playback and all map/planner inputs',
                  actuator_authority=False, playback_topics=list(play_topics), task_ns=task, planner=args.planner,
                  guarded_shadow=shadow,frame_id=frame,
                  commands={'planner':planner,'player':player}, input_grid=[], costmap_grid=[])
    last = {}
    clock = 0
    terrain = None

    def on_clock(msg):
        nonlocal clock
        clock = ns(msg.clock)

    def grid(key,msg):
        nonlocal terrain
        detail,observed,values = snapshot(msg,key=='costmap_grid',frame=frame)
        changed = key not in last or last[key] != observed
        report[key].append(dict(source_ns=ns(msg.header.stamp), replay_clock_ns=clock,
                                content_changed=changed,**detail))
        last[key]=observed
        if key == 'costmap_grid':
            terrain = detail,values

    latched = QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Clock,'/clock',on_clock,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,map_topic,lambda msg:grid('input_grid',msg),latched)
    node.create_subscription(Costmap,COSTMAP,lambda msg:grid('costmap_grid',msg),latched)

    def wait(future, seconds):
        rclpy.spin_until_future_complete(node,future,timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('ROS request timed out')
        return future.result()

    processes = {}
    report['completed'] = False
    try:
        with ExitStack() as stack:
            def launch(name,cmd):
                log = stack.enter_context((out/f'{name}.log').open('x'))
                processes[name] = subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=log,
                                                    stderr=subprocess.STDOUT,start_new_session=True)
            launch('planner',planner)
            lifecycle = node.create_client(ChangeState,'/planner_server/change_state')
            if not lifecycle.wait_for_service(timeout_sec=8.):
                raise RuntimeError('Nav2 planner lifecycle service missing')

            def transition(which):
                msg = ChangeState.Request()
                msg.transition.id = which
                if not wait(lifecycle.call_async(msg),12.).success:
                    raise RuntimeError(f'Nav2 planner rejected lifecycle transition {which}')

            transition(Transition.TRANSITION_CONFIGURE)
            launch('player',player)
            transition(Transition.TRANSITION_ACTIVATE)
            deadline = time.monotonic()+(max(65.,(task[1]-task[0])/1e9+35.) if shadow else 65.)
            request = None
            client = ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
            while processes['player'].poll() is None:
                if time.monotonic()>deadline or processes['planner'].poll() is not None:
                    raise RuntimeError('required replay process stopped or timed out')
                rclpy.spin_once(node,timeout_sec=.1)
                if clock < task[1] or request is not None or terrain is None:
                    continue
                if not client.wait_for_server(timeout_sec=2.):
                    raise RuntimeError('Nav2 ComputePathToPose action missing')

                def pose(point):
                    result = PoseStamped()
                    result.header.frame_id = frame
                    result.pose.position.x,result.pose.position.y = point
                    result.pose.orientation.w = 1.
                    return result

                cmd = ComputePathToPose.Goal()
                probe_start,probe_goal = args.start,args.goal
                if args.observed_positive_probe:
                    probe_start,probe_goal = positive_probe(*terrain,args.start)
                cmd.start,cmd.goal = pose(probe_start),pose(probe_goal)
                cmd.use_start,cmd.planner_id = True,'GridBased'
                request_grid = terrain
                request = wait(client.send_goal_async(cmd),3.)
                result = wait(request.get_result_async(),5.) if request.accepted else None
                path = result.result.path if result else None
                points = [(p.pose.position.x,p.pose.position.y) for p in path.poses] if path else []
                detail,values = terrain
                contacts = path_contacts(detail,values,points)
                before_contacts = path_contacts(*request_grid,points)
                clear = bool(result and result.status == GoalStatus.STATUS_SUCCEEDED
                             and path.header.frame_id == frame and points
                             and not (contacts['count'] or before_contacts['count']))
                report['plan'] = dict(start=probe_start,goal=probe_goal,action_accepted=request.accepted,
                    kind='known_free_generic_wiring' if args.observed_positive_probe else 'fixed_probe',
                    direct_segment_clear=path_clear(*request_grid,[probe_start,probe_goal]),
                    action_status=int(result.status) if result else None, path_xy=points, grid_path_clear=clear,
                    start_cost=cell(detail,values,probe_start), goal_cost=cell(detail,values,probe_goal),
                    recommendation='DISPLAY_PATH' if clear else 'STOP', source_clock_ns=clock,
                    contacts_before=before_contacts, contacts_after=contacts,
                    connectivity=traversable_components(detail,values))
                (out/'plan_costmap.json').write_text(json.dumps(dict(grid=detail,values=values))+'\n')
            if processes['player'].returncode or request is None:
                raise RuntimeError('bag replay or planner request did not complete')
            report['topic_graph'] = dict(node.get_topic_names_and_types())
            if any('cmd_vel' in t or 'thruster' in t or t in ('/bluerov2/odometry','/ground_truth')
                   for t in report['topic_graph']):
                raise RuntimeError('unexpected control or truth topic in isolated ROS graph')
            report['input_statistics'] = window_stats(report['input_grid'],*task,'source_ns')
            report['costmap_statistics'] = window_stats(report['costmap_grid'],*task,'source_ns')
            if not (report['costmap_statistics']['content_changes'] > 1
                    and any(r['occupied_cells'] for r in report['costmap_grid'])):
                raise RuntimeError('Nav2 did not consume successive observed obstacle maps')
            report['completed'] = True
    except (OSError,RuntimeError,ValueError,KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
    finally:
        for process in reversed(list(processes.values())):
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait(timeout=3)
        report['process_exit'] = {name:p.returncode for name,p in processes.items()}
        (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()
    return report['completed']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source',type=lambda value: Path(value).resolve())
    ap.add_argument('output',type=lambda value: Path(value).resolve())
    ap.add_argument('--domain',type=int,required=True)
    ap.add_argument('--start',type=float,nargs=2,required=True)
    ap.add_argument('--goal',type=float,nargs=2,required=True)
    ap.add_argument('--observed-positive-probe',action='store_true',
                    help='labelled extra wiring test with endpoints selected inside the observed costmap')
    ap.add_argument('--planner',choices=('navfn','smac2d'),default='navfn',
                    help='isolated planner comparison using the same observed costmap and unknown-space rule')
    ap.add_argument('--guarded-shadow',action='store_true',
                    help='display-only guarded projection in stage3_odom, never a flight map')
    args = ap.parse_args()
    if not 1 <= args.domain <= 232 or args.domain == 73:
        ap.error('use an unused domain distinct from the simulation domain')
    if not all(map(math.isfinite,(*args.start,*args.goal))) or args.start == args.goal:
        ap.error('use two distinct finite XY positions')
    failed = args.output.with_name(args.output.name+'_failed')
    if args.output.exists() or failed.exists():
        ap.error('use a fresh output name, including after a failed replay')
    ok = replay(args)
    if not ok:
        args.output.rename(failed)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
