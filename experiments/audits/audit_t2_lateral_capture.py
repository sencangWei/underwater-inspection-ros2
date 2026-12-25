"""Evaluate two-structure T2 coverage against simulated geometry after recording."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import re
import sqlite3
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from t2_planar_sonar_map import NS, ROOT, read_topic, source_ns


TARGETS = ('pillar_main', 'pillar_side')
RANGE_TOLERANCE_M = .18  # The existing solver's final correspondence gate, for evaluation only.


def cylinder_ray(at, ray, center, radius, height):
    """First forward centerline intersection with a vertical cylinder side."""
    offset = at[:2]-center[:2]
    a = ray[:2]@ray[:2]
    if a <= 1e-10:
        return None
    b = 2*(ray[:2]@offset)
    c = offset@offset-radius**2
    disc = b*b-4*a*c
    if disc < 0:
        return None
    for r in ((-b-np.sqrt(disc))/(2*a), (-b+np.sqrt(disc))/(2*a)):
        if r > 0 and abs(at[2]+r*ray[2]-center[2]) <= height/2:
            return float(r)
    return None


def scene_targets(xml):
    result = {}
    for name in TARGETS:
        node = xml.find(f'./static[@name="{name}"]')
        if node is None or node.get('type') != 'cylinder':
            raise ValueError(f'{name}: expected the recorded cylinder')
        center = np.array([float(v) for v in node.find('world_transform').get('xyz').split()])
        dim = node.find('dimensions')
        result[name] = (center, float(dim.get('radius')), float(dim.get('height')))
    return result


def counts_in_window(beams, lo, hi):
    return {name: len({r['bearing_bin'] for r in beams
                       if r['confirmed_target'] == name and lo <= r['source_ns'] <= hi})
            for name in TARGETS}


def native_acoustic_decisions(text):
    applied = {}
    for kind, fields in re.findall(r'\[STAGE2_RELATIVE_XY_(FACTOR|REJECT)\] ([^\n]+)', text):
        row = dict(s.split('=', 1) for s in fields.split() if '=' in s)
        pair = (int(row['reference_ns']), int(row['moving_ns']))
        if pair in applied:
            raise ValueError('duplicate acoustic factor decision')
        applied[pair] = {'decision': kind, 'reason': row.get('reason')}
    return applied


def stopping_observation(stamps, xyz, event, terminal_ns, commands):
    cut = event['source_ns']
    take = (stamps >= cut) & (stamps <= terminal_ns)
    path, ticks = xyz[take, :2], stamps[take]
    span = np.linalg.norm(path-path[0], axis=1) if len(path) else []
    applied = [m.wrench.force for m in commands if cut < source_ns(m.header.stamp) <= terminal_ns]
    approach = (stamps >= cut-NS//5) & (stamps <= cut)
    before, before_ticks = xyz[approach, :2], stamps[approach]
    if len(before_ticks) > 1 and before_ticks[-1] > before_ticks[0]:
        initial_speed = float(np.linalg.norm(before[-1]-before[0])/(float(before_ticks[-1]-before_ticks[0])/NS))
    else:
        initial_speed = None
    if len(ticks) > 1 and ticks[-1]-ticks[0] >= NS//5:
        j = int(ticks.searchsorted(ticks[-1]-NS//5))
        dt = (ticks[-1]-ticks[j])/NS
        end_speed = float(np.linalg.norm(path[-1]-path[j])/dt) if dt > 0 else None
    else:
        end_speed = None
    return dict(trigger=event, observed_source_seconds=(terminal_ns-cut)/NS,
                truth_pose_samples=len(path), max_planar_slip_m=float(np.max(span)) if len(span) else None,
                terminal_planar_slip_m=float(span[-1]) if len(span) else None,
                displacement_ne_m=(path[-1]-path[0]).tolist() if len(path) else None,
                speed_over_last_0_2_s_before_trigger_mps=initial_speed,
                tail_speed_over_last_0_2_s_mps=end_speed,
                wrench_count_after_trigger=len(applied),
                nonzero_horizontal_wrenches_after_trigger=sum(int(abs(f.x)+abs(f.y)>1e-9) for f in applied),
                maximum_horizontal_wrench_after_trigger_n=max((float(np.hypot(f.x, f.y)) for f in applied),
                                                            default=None))


def aligned_planar_drift(truth_ns, truth_xy, truth_yaw, estimate_ns, estimate_xy, estimate_yaw, origin):
    """Align once at the first matched sample, then compare without refitting."""
    if not len(estimate_ns) or np.any(np.diff(estimate_ns) <= 0):
        return []
    j = np.searchsorted(truth_ns, estimate_ns)
    valid = (j > 0) & (j < len(truth_ns))
    j = j[valid]
    t, xy, yaw = estimate_ns[valid], estimate_xy[valid], estimate_yaw[valid]
    gaps = truth_ns[j]-truth_ns[j-1]
    keep = gaps <= 30_000_000
    j, t, xy, yaw, gaps = j[keep], t[keep], xy[keep], yaw[keep], gaps[keep]
    if not len(t) or t[0]-origin > 250_000_000:
        return []
    w = (t-truth_ns[j-1])/gaps
    truth = truth_xy[j-1]+w[:, None]*(truth_xy[j]-truth_xy[j-1])
    yaw_unwrapped = np.unwrap(truth_yaw)
    tyaw = yaw_unwrapped[j-1]+w*(yaw_unwrapped[j]-yaw_unwrapped[j-1])
    angle = tyaw[0]-yaw[0]
    c, s = np.cos(angle), np.sin(angle)
    estimated = (xy-xy[0]) @ np.array([[c, s], [-s, c]])
    actual = truth-truth[0]
    yaw_delta = (yaw+angle-tyaw+np.pi) % (2*np.pi)-np.pi
    return [dict(source_ns=int(tick), task_s=(tick-origin)/NS,
                 actual_n_m=a[0], actual_e_m=a[1], estimate_n_m=e[0], estimate_e_m=e[1],
                 planar_error_m=float(np.linalg.norm(a-e)), yaw_error_deg=float(np.degrees(ye)))
            for tick, a, e, ye in zip(t, actual, estimated, yaw_delta)]


def relative_body_xy(ticks, xy, yaw, reference_ns, moving_ns, max_gap_ns):
    """Interpolate two sampled poses and express their delta in reference FRD."""
    query = [reference_ns, moving_ns]
    j = np.searchsorted(ticks, query)
    if np.any(j == 0) or np.any(j == len(ticks)) or np.any(ticks[j]-ticks[j-1] > max_gap_ns):
        return None
    w = (query-ticks[j-1])/(ticks[j]-ticks[j-1])
    at = xy[j-1]+w[:, None]*(xy[j]-xy[j-1])
    yaw = np.unwrap(yaw)
    a = yaw[j[0]-1]+w[0]*(yaw[j[0]]-yaw[j[0]-1])
    n, e = at[1]-at[0]
    c, s = np.cos(a), np.sin(a)
    return np.array([c*n+s*e, -s*n+c*e])


def audit(run):
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    from ping360_stream import old

    events = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    task = next((e for e in events if e['event'] == 'task_started'), None)
    run_end = next((e for e in reversed(events) if e['event'] in ('run_finished', 'run_failed')), None)
    task_end = next((e for e in events if e['event'] == 'task_finished'), None)
    end = task_end or run_end
    origin = task['source_ns'] if task else None
    terminal = end['source_ns'] if end else None
    if origin is None or terminal is None:
        return dict(run=run.name, completed=False, terminal=run_end,
                    reason='no started task or no terminal event'), [], np.empty((0, 2)), []
    (bag,) = (run/'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        beams = read_topic(db, old.SONAR, LaserScan)
        truth = read_topic(db, '/bluerov2/odometry', Odometry)
        stop = next((e for e in events if e['event'] == 'sonar_standoff_requested'), None)
        commands = read_topic(db, '/bluerov2/thruster_manager/input_stamped', WrenchStamped) if stop else []
        estimate = read_topic(db, '/stage2/feedback/odometry', Odometry)
    if any(m.header.frame_id != 'world_ned' for m in truth):
        raise ValueError('offline truth frame is not world_ned')
    stamps = np.array([source_ns(m.header.stamp) for m in truth], dtype=np.int64)
    if len(stamps) < 2 or np.any(np.diff(stamps) <= 0):
        raise ValueError('nonmonotonic or missing offline geometry reference')
    base = int(stamps[0])
    coordinates = [m.pose.pose.position for m in truth]
    quaternions = [m.pose.pose.orientation for m in truth]
    xyz = np.array([[p.x, p.y, p.z] for p in coordinates])
    angles = Rotation.from_quat([[q.x, q.y, q.z, q.w] for q in quaternions])
    interpolate = Slerp((stamps-base)/NS, angles)
    tyaw = angles.as_euler('xyz')[:, 2]
    estimates_by_time = {source_ns(m.header.stamp): m.pose.pose for m in estimate
                         if m.header.frame_id == 'local_ned' and m.child_frame_id == 'bluerov2/base_link'
                         and origin <= source_ns(m.header.stamp) <= terminal}
    drift = []
    if estimates_by_time:
        et = np.array(sorted(estimates_by_time), dtype=np.int64)
        ep = [estimates_by_time[t] for t in et]
        exy = np.array([[p.position.x, p.position.y] for p in ep])
        eq = [[q.x, q.y, q.z, q.w] for q in (p.orientation for p in ep)]
        eyaw = Rotation.from_quat(eq).as_euler('xyz')[:, 2]
        drift = aligned_planar_drift(stamps, xyz[:, :2], tyaw, et, exy, eyaw, origin)
    figures = scene_targets(ET.parse(run/'config_snapshot/world.scn'))
    lever, mount = old.mount(run)
    hits = []
    for raw, msg in zip(old.native_rows(beams), beams):
        t = raw['stamp_ns']
        j = int(stamps.searchsorted(t))
        if not origin <= t <= terminal or j <= 0 or j == len(stamps) or stamps[j]-stamps[j-1] > 30_000_000:
            continue
        rotation = interpolate((t-base)/NS)
        u = (t-int(stamps[j-1]))/int(stamps[j]-stamps[j-1])
        at = (1-u)*xyz[j-1]+u*xyz[j]+rotation.apply(lever)
        alpha = raw['angle_rad']
        ray = rotation.apply(mount @ np.array([np.cos(alpha), np.sin(alpha), 0.]))
        candidates = [(d, name) for name, geom in figures.items()
                      if (d := cylinder_ray(at, ray, *geom)) is not None]
        distance, target = min(candidates, default=(None, None))
        possible = distance is not None and min(msg.ranges) <= distance <= max(msg.ranges)
        measured = raw['range_m']
        confirmed = target if possible and measured is not None and abs(distance-measured) <= RANGE_TOLERANCE_M else None
        hits.append(dict(source_ns=t, task_s=(t-origin)/NS, bearing_bin=raw['bearing_bin'],
                         predicted_target=target, ray_range_m=distance, native_in_range=possible,
                         observed_range_m=measured, confirmed_target=confirmed))
    records = [json.loads(x) for x in (run/'ping360.jsonl').read_text().splitlines()]
    decisions = native_acoustic_decisions((run/'run.log').read_text())
    acoustic = []
    for row in records:
        if row['event'] != 'published' or not origin <= row['reference_ns'] < row['moving_ns'] <= terminal:
            continue
        ref, mov = row['reference_ns'], row['moving_ns']
        cover = counts_in_window(hits, row['support_first_ns'], row['support_last_ns'])
        measured = row.get('T_reference_moving')
        true_relative = relative_body_xy(stamps, xyz[:, :2], tyaw, ref, mov, 30_000_000)
        estimate_relative = (relative_body_xy(et, exy, eyaw, ref, mov, 140_000_000)
                             if estimates_by_time else None)
        delta = [measured[k] for k in ('x_m','y_m')] if measured else None
        acoustic.append(dict(task_s=(mov-origin)/NS, pair=[row['reference_id'],row['moving_id']],
                             confirmed_bins=cover, both_structures=all(v >= 3 for v in cover.values()),
                             native=decisions.get((ref, mov), {'decision': 'NOT_OBSERVED'}),
                             acoustic_delta_body_m=delta,
                             truth_delta_body_m=true_relative.tolist() if true_relative is not None else None,
                             online_router_delta_body_m=estimate_relative.tolist() if estimate_relative is not None else None,
                             acoustic_error_m=(float(np.linalg.norm(true_relative-delta))
                                               if delta is not None and true_relative is not None else None)))
    grouped = []
    for row in records:
        if row['event'] != 'traversal' or not origin <= row['start_ns'] < row['end_ns'] <= terminal:
            continue
        cover = counts_in_window(hits, row['start_ns'], row['end_ns'])
        grouped.append(dict(scan=row['scan_id'], start_s=(row['start_ns']-origin)/NS,
                            end_s=(row['end_ns']-origin)/NS, confirmed_bins=cover,
                            both_structures=all(v >= 3 for v in cover.values())))
    path = xyz[(stamps>=origin)&(stamps<=terminal), :2]
    relative_path = path - path[0] if len(path) else path
    clear = {name: float(np.min(np.linalg.norm(path-center[:2],axis=1))-radius)
             for name, (center,radius,_) in figures.items()} if len(path) else {}
    summary = dict(run=run.name, completed=bool(run_end and run_end['event']=='run_finished'),
                   terminal=run_end, task_terminal=end, task_completed=task_end is not None,
                   truth_use='offline geometry evaluation only; no sonar, estimator or control input',
                   task_s=(terminal-origin)/NS, assessed_beams=len(hits),
                   confirmed_pillar_beams=dict(Counter(r['confirmed_target'] for r in hits if r['confirmed_target'])),
                   both_pillars_traversals=sum(r['both_structures'] for r in grouped), traversals=grouped,
                   both_pillars_accepted_packets=sum(r['both_structures'] for r in acoustic),
                   accepted_task_packets=acoustic, minimum_center_clearance_m=clear,
                   admitted_native_packets=sum(r['native']['decision'] == 'FACTOR' for r in acoustic),
                   actual_horizontal_extent_m=np.ptp(relative_path, axis=0).tolist() if len(path) else None,
                   fixed_alignment_drift=(dict(matched_samples=len(drift), final=drift[-1],
                       first_error_over_0_5_m=next((r for r in drift if r['planar_error_m'] > .5), None),
                       first_error_over_1_m=next((r for r in drift if r['planar_error_m'] > 1.), None),
                       maximum_error_m=max(r['planar_error_m'] for r in drift)) if drift else None),
                   stop_observation=stopping_observation(stamps, xyz, stop, terminal, commands) if stop else None)
    return summary, hits, relative_path, drift


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run', type=Path)
    p.add_argument('out', type=Path)
    args = p.parse_args()
    out = args.out
    if out.exists() or out.with_name(out.name+'_failed').exists():
        p.error('use a new evidence directory')
    summary, hits, path, drift = audit(args.run.resolve())
    out.mkdir(parents=True, exist_ok=False)
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    if drift:
        with (out/'planar-drift-evaluation.csv').open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=drift[0].keys())
            writer.writeheader()
            writer.writerows(drift)
        fig, axes = plt.subplots(2, 1, figsize=(8, 6), sharex=True, layout='constrained')
        for axis, key in zip(axes, ('n', 'e')):
            axis.plot([r['task_s'] for r in drift], [r[f'actual_{key}_m'] for r in drift], label='Truth (evaluation only)')
            axis.plot([r['task_s'] for r in drift], [r[f'estimate_{key}_m'] for r in drift], label='SVIn2 feedback')
            axis.set_ylabel(f'{"North" if key == "n" else "East"} from first match (m)')
            axis.grid(alpha=.2)
            axis.legend()
        axes[-1].set_xlabel('Task source time (s)')
        fig.savefig(out/'estimated-vs-actual-displacement.png', dpi=145)
        plt.close(fig)
    if hits:
        with (out/'beam-geometry-evaluation.csv').open('x', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=hits[0].keys())
            writer.writeheader()
            writer.writerows(hits)
        fig, ax = plt.subplots(figsize=(9, 4.2), layout='constrained')
        for name in TARGETS:
            points = [(r['task_s'], r['observed_range_m']) for r in hits if r['confirmed_target'] == name]
            if points:
                ax.scatter(*zip(*points), s=10, label=name)
        if summary['confirmed_pillar_beams']:
            ax.legend()
        ax.set(xlabel='Task source time (s)', ylabel='Measured slant range (m)',
               title='T2 actual sonar returns attributed to each pillar (evaluation only)')
        ax.grid(alpha=.2)
        fig.savefig(out/'two-structure-coverage.png', dpi=145)
        plt.close(fig)
    if len(path):
        fig, ax = plt.subplots(figsize=(6, 5), layout='constrained')
        ax.plot(path[:, 1], path[:, 0])
        ax.scatter([path[0, 1], path[-1, 1]], [path[0, 0], path[-1, 0]], c=['C2','C1'])
        ax.set(xlabel='East from start (m)', ylabel='North from start (m)', aspect='equal',
               title='Actual lateral capture path (evaluation only)')
        ax.grid(alpha=.2)
        fig.savefig(out/'measured-travel.png', dpi=140)
        plt.close(fig)
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
