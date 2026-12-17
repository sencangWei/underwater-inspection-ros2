import argparse, json, math, os, signal, subprocess, tempfile, time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient


def write_params(path, res, robot_radius, inflation_radius):
    cfg = {
        'planner_server': {'ros__parameters': {
            'use_sim_time': False, 'planner_plugins': ['GridBased'],
            'GridBased': {'plugin': 'nav2_smac_planner/SmacPlanner2D', 'tolerance': 0.0,
                          'allow_unknown': False, 'downsample_costmap': False,
                          'smoother': {'max_iterations': 0}}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {
            'use_sim_time': False, 'global_frame': 'stage3_map',
            'robot_base_frame': 'stage3_base_link', 'transform_tolerance': 0.5,
            'rolling_window': False, 'resolution': res, 'robot_radius': robot_radius,
            'track_unknown_space': True, 'update_frequency': 5.0, 'publish_frequency': 5.0,
            'plugins': ['static_layer', 'inflation'],
            'static_layer': {'plugin': 'nav2_costmap_2d::StaticLayer',
                             'map_topic': '/stage3/rviz/ogm',
                             'map_subscribe_transient_local': True,
                             'subscribe_to_updates': False, 'footprint_clearing_enabled': False},
            'inflation': {'plugin': 'nav2_costmap_2d::InflationLayer',
                          'inflation_radius': inflation_radius,
                          'cost_scaling_factor': 3.0, 'inflate_unknown': False}}}}}
    Path(path).write_text(yaml.safe_dump(cfg))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('export_dir', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--start', type=float, nargs=2, required=True)
    ap.add_argument('--goal', type=float, nargs=2, required=True)
    ap.add_argument('--robot-radius', type=float, default=.30)
    ap.add_argument('--inflation-radius', type=float, default=.55)
    ap.add_argument('--domain', type=int, default=229)
    args = ap.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    rclpy.init(args=[])
    node = Node('live_map_nav2_probe')
    g = np.load(args.export_dir / 'stitched_octomap_grid.npz')
    grid = np.asarray(g['grid'], dtype=np.int8)
    res = float(g['resolution'])
    msg = OccupancyGrid()
    msg.header.frame_id = 'stage3_map'
    msg.info.resolution = res
    msg.info.width, msg.info.height = int(grid.shape[1]), int(grid.shape[0])
    msg.info.origin.position.x, msg.info.origin.position.y = map(float, g['origin'][:2])
    msg.info.origin.orientation.w = 1.
    msg.data = grid.ravel().tolist()
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(OccupancyGrid, '/stage3/rviz/ogm', qos)
    tf = StaticTransformBroadcaster(node)
    tfs = TransformStamped()
    tfs.header.frame_id = 'stage3_map'; tfs.child_frame_id = 'stage3_base_link'
    tfs.transform.rotation.w = 1.
    tf.sendTransform(tfs)
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)

    args.output.mkdir(parents=True, exist_ok=True)
    params = args.output / 'nav2_probe.yaml'
    write_params(params, res, args.robot_radius, args.inflation_radius)
    env = dict(os.environ)
    planner = ['ros2', 'run', 'nav2_planner', 'planner_server', '--ros-args', '--params-file', str(params)]
    lifecycle = ['ros2', 'run', 'nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
                 '-r', '__node:=probe_lifecycle', '-p', 'autostart:=true', '-p', 'node_names:=[planner_server]']
    procs = {}
    report = dict(export_dir=str(args.export_dir), start=args.start, goal=args.goal,
                  resolution=res, robot_radius=args.robot_radius,
                  inflation_radius=args.inflation_radius, frame='stage3_map')
    try:
        for name, cmd in (('planner', planner), ('lifecycle', lifecycle)):
            log = open(args.output / f'{name}.log', 'w')
            procs[name] = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log,
                                           stderr=subprocess.STDOUT, start_new_session=True, env=env)
        client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        deadline = time.monotonic() + 20
        ok = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            if client.server_is_ready():
                ok = True; break
        report['action_server_ready'] = ok
        if ok:
            def pose(p):
                m = PoseStamped(); m.header.frame_id = 'stage3_map'
                m.pose.position.x, m.pose.position.y = float(p[0]), float(p[1])
                m.pose.orientation.w = 1.; return m
            goal = ComputePathToPose.Goal()
            goal.start, goal.goal = pose(args.start), pose(args.goal)
            goal.use_start, goal.planner_id = True, 'GridBased'
            fut = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5)
            handle = fut.result() if fut.done() else None
            report['goal_accepted'] = bool(handle and handle.accepted) if handle else False
            if handle and handle.accepted:
                rf = handle.get_result_async()
                rclpy.spin_until_future_complete(node, rf, timeout_sec=8)
                result = rf.result() if rf.done() else None
                report['action_status'] = int(result.status) if result else None
                path = result.result.path.poses if result and result.result else []
                pts = [(p.pose.position.x, p.pose.position.y) for p in path]
                report['path_xy'] = pts
                report['path_points'] = len(pts)
                report['path_length_m'] = float(sum(math.dist(a,b) for a,b in zip(pts,pts[1:])))
    except Exception as exc:
        report['error'] = repr(exc)
    finally:
        for p in procs.values():
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try: p.wait(timeout=3)
                except Exception: os.killpg(p.pid, signal.SIGKILL)
        (args.output / 'result.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
