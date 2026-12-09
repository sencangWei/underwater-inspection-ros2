"""Display-only Smac requests before and after a B0 dynamic map change."""

import argparse
import json
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from run_b0_costmap_replay import COSTMAP, FRAME, cell, ns, path_contacts, snapshot


START, GOAL = (0.70, 0.), (2.67, 0.)
QUERY_OFFSETS_S = (('before', 3.), ('after', 19.))
PILOT_EVENT = '/stage2/pilot/event'


def spin_result(node, future, seconds=4.):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError('Nav2 request timed out')
    return future.result()


def probe(output, goal=GOAL):
    report = {'completed': False, 'feedback_source': 'svin2', 'actuator_authority': False,
              'grid_history': [], 'requests': {}, 'subscriptions': ['/clock', PILOT_EVENT, COSTMAP]}
    clock = task = None
    terrain = None
    previous = None
    rclpy.init()
    node = rclpy.create_node('stage3_dynamic_display_probe')

    def on_clock(msg):
        nonlocal clock
        clock = ns(msg.clock)

    def on_event(msg):
        nonlocal task
        event = json.loads(msg.data)
        if event.get('event') == 'task_started' and event.get('feedback_source') == 'svin2':
            task = event['source_ns']
            report['task_started_source_ns'] = task

    def on_costmap(msg):
        nonlocal terrain, previous
        if msg.metadata.size_x == 0 or msg.metadata.size_y == 0 or msg.header.frame_id != FRAME:
            return
        detail, observed, values = snapshot(msg, True)
        changed = previous != observed
        previous = observed
        terrain = detail, values, ns(msg.header.stamp)
        report['grid_history'].append(dict(source_ns=terrain[2], received_clock_ns=clock,
                                          content_changed=changed, **detail))

    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    node.create_subscription(String, PILOT_EVENT, on_event, 10)
    node.create_subscription(Costmap, COSTMAP, on_costmap,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    service = node.create_client(ChangeState, '/planner_server/change_state')
    action = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    try:
        if not service.wait_for_service(timeout_sec=8.):
            raise RuntimeError('Nav2 lifecycle service not found')
        for state in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            command = ChangeState.Request()
            command.transition.id = state
            if not spin_result(node, service.call_async(command), 20.).success:
                raise RuntimeError(f'Nav2 lifecycle transition {state} rejected')
        deadline = time.monotonic() + 50.
        while len(report['requests']) < len(QUERY_OFFSETS_S):
            if time.monotonic() > deadline:
                raise RuntimeError('timed out before both source-time planning requests')
            rclpy.spin_once(node, timeout_sec=.10)
            if task is None or clock is None or terrain is None:
                continue
            label, offset = QUERY_OFFSETS_S[len(report['requests'])]
            if clock < task + int(offset*1e9):
                continue
            if not action.wait_for_server(timeout_sec=2.):
                raise RuntimeError('Nav2 action not found')
            initial = terrain
            request_ns = clock

            def pose(point):
                msg = PoseStamped()
                msg.header.frame_id = FRAME
                msg.pose.position.x, msg.pose.position.y = point
                msg.pose.orientation.w = 1.
                return msg

            command = ComputePathToPose.Goal()
            command.start, command.goal = pose(START), pose(goal)
            command.use_start, command.planner_id = True, 'GridBased'
            handle = spin_result(node, action.send_goal_async(command))
            result = spin_result(node, handle.get_result_async()) if handle.accepted else None
            path = result.result.path if result else None
            points = [(p.pose.position.x, p.pose.position.y) for p in path.poses] if path else []
            checks = [path_contacts(*grid[:2], points) for grid in (initial, terrain)]
            safe = bool(result and result.status == GoalStatus.STATUS_SUCCEEDED and points
                        and path.header.frame_id == FRAME and all(x['count'] == 0 for x in checks))
            detail, values, stamp = initial
            obstacle_samples = [cell(detail, values, (x, 0.05)) for x in (1.72, 1.82, 1.92, 2.02, 2.12)]
            report['requests'][label] = dict(request_source_ns=request_ns, costmap_stamp_ns=stamp,
                action_accepted=handle.accepted, status=result.status if result else None,
                start=START, goal=goal, start_cost=cell(detail, values, START), goal_cost=cell(detail, values, goal),
                central_crossing_costs=obstacle_samples, path_xy=points, grid_checks=checks,
                recommendation='DISPLAY_PATH' if safe else 'STOP')
            (output/f'costmap_{label}.json').write_text(json.dumps(dict(grid=detail, values=values))+'\n')
        report['completed'] = True
    except (RuntimeError, ValueError, KeyboardInterrupt) as exc:
        report['error'] = str(exc) or type(exc).__name__
    finally:
        (output/'dynamic_plans.json').write_text(json.dumps(report, indent=2)+'\n')
        # The parent runner owns process lifetime. Remain an observer until capture exits.
        if report['completed']:
            try:
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
        node.destroy_node()
        rclpy.try_shutdown()
    return int(not report['completed'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--goal-x', type=float, default=GOAL[0])
    args = parser.parse_args()
    raise SystemExit(probe(args.output, (args.goal_x, 0.)))
