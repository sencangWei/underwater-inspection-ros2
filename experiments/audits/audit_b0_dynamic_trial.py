"""Score recorded B0 dynamic planning after shutdown, never feeding truth to ROS."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path

from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.msg import Costmap
from rclpy.serialization import deserialize_message

from run_b0_costmap_replay import COSTMAP, MAP, ns, path_contacts, snapshot, window_stats
from run_b0_dynamic_trial import OBSTACLE_TRUTH
from score_b0_clouds import bag_messages


def count_grids(db, start, stop, *, costmap=False):
    rows = []
    last = None
    topic, message = (COSTMAP, Costmap) if costmap else (MAP, OccupancyGrid)
    for raw, in bag_messages(db, topic):
        msg = deserialize_message(raw, message)
        tick = ns(msg.header.stamp)
        if not tick:
            continue
        _, observed, _ = snapshot(msg, costmap)
        rows.append(dict(source_ns=tick, content_changed=observed != last))
        last = observed
    return window_stats(rows, start, stop, 'source_ns')


def obstacle_samples(db):
    poses = {}
    for raw, in bag_messages(db, OBSTACLE_TRUTH):
        msg = deserialize_message(raw, Odometry)
        if (msg.header.frame_id, msg.child_frame_id) != ('world_ned', 'moving_obstacle'):
            raise ValueError('unexpected animated obstacle truth frame')
        p = msg.pose.pose.position
        poses[ns(msg.header.stamp)] = [p.x, p.y, p.z]
    return poses


def audit(source, out):
    if not json.loads((source/'summary.json').read_text())['completed']:
        raise ValueError('live trial did not complete')
    probe = json.loads((source/'dynamic_plans.json').read_text())
    if not probe['completed'] or probe['actuator_authority']:
        raise ValueError('need both completed display-only requests')
    (db,) = (source/'raw').glob('*.db3')
    events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
    start, stop = (next(r['source_ns'] for r in events if r['event'] == e)
                   for e in ('task_started', 'task_finished'))
    poses = obstacle_samples(db)
    if not poses:
        raise ValueError('missing obstacle evaluation ground truth')
    states = {}
    costs = {}
    for name in ('before', 'after'):
        request = probe['requests'][name]
        truth_tick = min(poses, key=lambda t: abs(t-request['request_source_ns']))
        if abs(truth_tick-request['request_source_ns']) > 50_000_000:
            raise ValueError(f'unmatched original obstacle pose for {name} planning request')
        pos = poses[truth_tick]
        states[name] = dict(truth_world_ned=pos, truth_ns=truth_tick, **request)
        costs[name] = json.loads((source/f'costmap_{name}.json').read_text())
    before, after = (states[name] for name in ('before', 'after'))
    moved = after['truth_world_ned'][1] - before['truth_world_ned'][1]
    if not (moved >= 1. and before['truth_world_ned'][1] < -.6
            and abs(after['truth_world_ned'][1]) <= .15):
        raise ValueError('requests did not bracket the intended physical crossing')
    prior_path = before['path_xy']
    conflicts = path_contacts(costs['after']['grid'], costs['after']['values'], prior_path)
    has_advance = bool(prior_path and before['recommendation'] == 'DISPLAY_PATH' and conflicts['count'])
    changed_to_lethal = sum(a == 254 and b != 254 and b is not None
                            for b, a in zip(before['central_crossing_costs'], after['central_crossing_costs']))
    blocked_or_routed = after['action_accepted'] and (after['recommendation'] == 'STOP'
                         or bool(after['path_xy']) and not any(x['count'] for x in after['grid_checks']))
    report = dict(source=str(source), feedback_source='svin2', actuator_authority=False,
                  truth_role='read only after both planner requests and shutdown to score crossing times',
                  task_source_ns=[start, stop], crossing_motion_m=moved, requests=states,
                  traversed_previous_path_became_blocked=has_advance, previous_path_contacts=conflicts,
                  new_lethal_crossing_samples=changed_to_lethal,
                  dynamic_occupied_response=bool(changed_to_lethal and blocked_or_routed),
                  positive_transition=bool(has_advance and blocked_or_routed),
                  input_grid=count_grids(db, start, stop),
                  costmap_grid=count_grids(db, start, stop, costmap=True))
    (out/'dynamic_audit.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('source', type=lambda v: Path(v).resolve())
    options = cli.parse_args()
    if (options.source/'dynamic_audit.json').exists():
        cli.error('preserve existing evidence')
    print(json.dumps(audit(options.source, options.source), indent=2))
