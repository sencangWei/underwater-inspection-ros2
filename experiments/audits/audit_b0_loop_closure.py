"""Audit live B0 loop detection, map correction and admitted local odometry."""

import argparse
from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rtabmap_msgs.msg import Info
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from audit_b0_live_rtabmap import INFO, POSE, PRIVATE_STATIC, PRIVATE_TF, STATUS, fault_windows, rows, task_window
from local_mapping_odom import BODY, ODOM, admitted_stamp, convert_odom, source_ns


MAP = 'stage3_map'
MAP_EDGE = (MAP, ODOM)
LOCAL_EDGE = (ODOM, BODY)
FEEDBACK = '/stage2/feedback/odometry'
PILOT = 'stage2_comparison_pilot'
# RTAB-Map 0.23 Link::kLocalSpaceClosure, distinct from kGlobalClosure (1).
LOCAL_SPACE_LINK = 2


def pose_components(position, quaternion):
    p = np.array((position.x, position.y, position.z))
    q = np.array((quaternion.x, quaternion.y, quaternion.z, quaternion.w))
    if np.isfinite(p).all() and np.isfinite(q).all() and np.linalg.norm(q) > 0:
        return p, Rotation.from_quat(q)
    return None


def from_tf(transform):
    return pose_components(transform.translation, transform.rotation)


def from_odom(odom):
    return pose_components(odom.pose.pose.position, odom.pose.pose.orientation)


def motion(before, after):
    if before is None or after is None:
        return None
    return {'translation_m': float(np.linalg.norm(after[0] - before[0])),
            'rotation_deg': float((before[1].inv() * after[1]).magnitude() * 180 / np.pi)}


def same_pose(before, after):
    # Numerical equality of duplicated poses, not a navigation tolerance.
    delta = motion(before, after)
    return delta is not None and max(delta.values()) <= 1e-9


@dataclass
class MapInfo:
    stamp: int
    receipt: int
    ref_id: int
    loop_id: int
    proximity_id: int
    correction: tuple[np.ndarray, Rotation] | None


def matching_tf_transition(map_tf, prior, event, next_info):
    if prior is None or event.correction is None or same_pose(prior.correction, event.correction):
        return None
    # TF is published periodically with a future stamp. Match the exact
    # corrections in receipt order inside the neighboring Info reports.
    earliest = prior.receipt
    latest = next_info.receipt if next_info is not None else float('inf')
    matches = [(a, b) for a, b in zip(map_tf, map_tf[1:])
               if earliest <= b[0] <= latest
               and same_pose(a[2], prior.correction) and same_pose(b[2], event.correction)]
    if len(matches) != 1:
        return None
    a, b = matches[0]
    return {
        'before_tf_source_ns': a[1], 'after_tf_source_ns': b[1],
        'change_recorder_receipt_ns': b[0],
        'change_receipt_minus_info_ms': (b[0] - event.receipt) / 1e6,
        **motion(a[2], b[2]),
    }


def adjacent_steps(ticks, poses, event_tick):
    i = bisect_left(ticks, event_tick)
    window = ticks[max(0, i - 2):i + 3]
    return [{'from_ns': a, 'to_ns': b, 'sample_interval_ms': (b - a) / 1e6, **motion(poses[a], poses[b])}
            for a, b in zip(window, window[1:])]


def event_audit(infos, map_tf, local, lo, hi, feedback_receipts=None, *, proximity=False):
    events = []
    references = {}
    ticks = sorted(local)
    for i, info in enumerate(infos):
        matched_id = info.proximity_id if proximity else info.loop_id
        if lo <= info.stamp <= hi and matched_id > 0:
            prior = infos[i - 1] if i else None
            after = infos[i + 1] if i + 1 < len(infos) else None
            matched_tick = references.get(matched_id)
            correction = motion(prior.correction, info.correction) if prior else None
            changed = correction is not None and not same_pose(prior.correction, info.correction)
            transition = matching_tf_transition(map_tf, prior, info, after) if changed else None
            correction_steps = []
            if transition is not None and feedback_receipts:
                receipt = transition['change_recorder_receipt_ns']
                after_tf = next((t for wall, t in feedback_receipts if wall >= receipt and t in local), None)
                if after_tf is not None:
                    correction_steps = adjacent_steps(ticks, local, after_tf)
            events.append({
                'source_ns': info.stamp, 'task_time_s': (info.stamp - lo) / 1e9,
                'ref_id': info.ref_id,
                ('proximity_detection_id' if proximity else 'loop_closure_id'): matched_id,
                'prior_matched_source_ns': matched_tick,
                'prior_matched_task_time_s': (matched_tick - lo) / 1e9 if matched_tick is not None else None,
                'match_source_separation_s': (info.stamp - matched_tick) / 1e9 if matched_tick is not None else None,
                'has_exact_admitted_local_pose': info.stamp in local,
                'estimated_offset_to_revisited_pose': motion(local.get(matched_tick), local.get(info.stamp)),
                'prior_info_source_ns': prior.stamp if prior else None, 'map_correction_delta': correction,
                'map_correction_changed': changed, 'matching_private_map_tf_change': transition,
                'local_pose_steps': adjacent_steps(ticks, local, info.stamp),
                'local_pose_steps_around_tf_change_receipt': correction_steps,
            })
        if info.ref_id > 0:
            references.setdefault(info.ref_id, info.stamp)
    return events


def spatial_links(database):
    if not database.is_file():
        return None
    with sqlite3.connect(database.as_uri() + '?mode=ro', uri=True) as db:
        return {tuple(sorted(pair)) for pair in db.execute(
            'SELECT from_id, to_id FROM Link WHERE type=?', (LOCAL_SPACE_LINK,))}


def audit(run):
    lo, hi, terminal, pilot_events = task_window(run)
    run_end = next((e['source_ns'] for e in pilot_events if e['event'] == 'run_finished'
                    and e['source_ns'] >= hi), hi)
    (bag,) = (run / 'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri() + '?mode=ro', uri=True) as db:
        admitted = {stamp for _, data in rows(db, STATUS)
                    if (stamp := admitted_stamp(json.loads(deserialize_message(data, String).data))) is not None}
        feedback, relayed = {}, {}
        relayed_stamps, feedback_receipts = set(), []
        for topic, poses in ((FEEDBACK, feedback), (POSE, relayed)):
            for wall, data in rows(db, topic):
                m = deserialize_message(data, Odometry)
                t = source_ns(m.header.stamp)
                if topic == POSE:
                    relayed_stamps.add(t)
                if t in admitted:
                    if topic == FEEDBACK:
                        converted = from_odom(convert_odom(m))
                    elif (m.header.frame_id, m.child_frame_id) == LOCAL_EDGE:
                        converted = from_odom(m)
                    else:
                        converted = None
                    if converted is not None:
                        poses[t] = converted
                        if topic == FEEDBACK:
                            feedback_receipts.append((wall, t))
        local = {t: p for t, p in relayed.items() if same_pose(p, feedback.get(t))}
        map_tf, local_tf, infos = [], {}, []
        edges = Counter()
        for topic in (PRIVATE_TF, PRIVATE_STATIC):
            for wall, data in rows(db, topic):
                for m in deserialize_message(data, TFMessage).transforms:
                    edge = m.header.frame_id, m.child_frame_id
                    edges[(topic, *edge)] += 1
                    t = source_ns(m.header.stamp)
                    if topic == PRIVATE_TF and edge == MAP_EDGE:
                        map_tf.append((wall, t, from_tf(m.transform)))
                    elif topic == PRIVATE_TF and edge == LOCAL_EDGE:
                        local_tf[t] = from_tf(m.transform)
        for wall, data in rows(db, INFO):
            m = deserialize_message(data, Info)
            if m.header.frame_id == MAP:
                infos.append(MapInfo(source_ns(m.header.stamp), wall, m.ref_id, m.loop_closure_id,
                                     m.proximity_detection_id, from_tf(m.odom_cache.map_to_odom)))

    task_infos = [e for e in infos if lo <= e.stamp <= hi]
    all_loops = event_audit(infos, map_tf, local, lo, run_end, feedback_receipts)
    events = [e for e in all_loops if e['source_ns'] <= hi]
    all_proximity = event_audit(infos, map_tf, local, lo, run_end, feedback_receipts, proximity=True)
    links = spatial_links(run / 'rtabmap.db')
    for event in all_proximity:
        node_pair = tuple(sorted((event['ref_id'], event['proximity_detection_id'])))
        event['retained_spatial_graph_link'] = node_pair in links if links is not None else None
    proximity_events = [e for e in all_proximity if e['source_ns'] <= hi]
    graph_path = run / 'stage3_observer/graph_endpoints.json'
    graph = json.loads(graph_path.read_text()) if graph_path.is_file() else {}
    pilot_topics = sorted(t for t, endpoints in graph.items()
                          if any(n['node'] == PILOT for n in endpoints['subscribers']))
    task_local = {t for t in local if lo <= t <= hi}
    task_relayed = {t for t in relayed_stamps if lo <= t <= hi}
    return {
        'run': run.name, 'task_start_ns': lo, 'task_end_ns': hi, 'run_end_ns': run_end,
        'terminal_event': terminal,
        'pilot_pauses': fault_windows(pilot_events, lo, hi),
        'rtabmap_info_count': len(task_infos),
        'positive_proximity_reports_not_counted_as_loops': sum(e.proximity_id > 0 for e in task_infos),
        'positive_loop_count': len(events),
        'loop_events_with_nonzero_info_correction': sum(e['map_correction_changed'] for e in events),
        'loop_events_with_matching_private_tf_change': sum(e['matching_private_map_tf_change'] is not None for e in events),
        'loop_events': events,
        'post_task_loop_events': [e for e in all_loops if e['source_ns'] > hi],
        'spatial_proximity_evidence': {
            'method': 'Estimate-aided spatial constraints, not global visual relocalization.',
            'unique_type2_graph_link_count': len(links) if links is not None else None,
            'events_with_retained_spatial_graph_link': sum(e['retained_spatial_graph_link'] is True
                                                           for e in proximity_events),
            'events_with_matching_private_tf_change': sum(e['matching_private_map_tf_change'] is not None
                                                            for e in proximity_events),
            'events': proximity_events,
            'post_task_observation_events': [e for e in all_proximity if e['source_ns'] > hi],
        },
        'local_pose_checks': {
            'relayed_pose_count': len(task_relayed), 'matched_converted_admitted_feedback_count': len(task_local),
            'relay_mismatch_source_ns': sorted(task_relayed - task_local),
            'private_local_tf_mismatch_source_ns': sorted(t for t in task_local if not same_pose(local[t], local_tf.get(t))),
        },
        'private_tf_edges': [{'topic': t, 'parent': a, 'child': b, 'count': n}
                             for (t, a, b), n in sorted(edges.items())],
        'private_dynamic_edges_exact': {(a, b) for t, a, b in edges if t == PRIVATE_TF} == {MAP_EDGE, LOCAL_EDGE},
        'private_tf_has_no_world_edge': not any(a.startswith('world') or b.startswith('world') for _, a, b in edges),
        'pilot_observed_subscriptions': pilot_topics,
        'pilot_uses_feedback_not_private_tf_observed': (
            FEEDBACK in pilot_topics and not any(t in pilot_topics for t in (PRIVATE_TF, PRIVATE_STATIC))
        ),
        'scope': 'Bag evidence only. Positive IDs are mapper detections, not independent geometric validation. '
                 'Without a matching nonzero map correction this does not prove continuity during a correction. '
                 'No continuity tolerance is assumed and no simulator truth is read.',
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    cli.add_argument('--output', type=Path)
    args = cli.parse_args()
    out = args.output or args.run / 'loop_closure_metrics.json'
    result = audit(args.run.resolve())
    with out.open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write('\n')
    print(f'{out}: {result["positive_loop_count"]} loop detections, '
          f'{result["loop_events_with_matching_private_tf_change"]} with matching private TF change; '
          f'{result["positive_proximity_reports_not_counted_as_loops"]} spatial proximity detections, '
          f'{result["spatial_proximity_evidence"]["events_with_matching_private_tf_change"]} with matching private TF change')


if __name__ == '__main__':
    main()
