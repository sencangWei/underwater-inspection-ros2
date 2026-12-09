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
                tail_speed_over_last_0_2_s_mps=end_speed,
                wrench_count_after_trigger=len(applied),
                nonzero_horizontal_wrenches_after_trigger=sum(int(abs(f.x)+abs(f.y)>1e-9) for f in applied))


def audit(run):
    from geometry_msgs.msg import WrenchStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    from ping360_stream import old

    events = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    task = next((e for e in events if e['event'] == 'task_started'), None)
    end = next((e for e in events if e['event'] in ('task_finished', 'run_failed')), None)
    origin = task['source_ns'] if task else None
    terminal = end['source_ns'] if end else None
    if origin is None or terminal is None:
        return dict(run=run.name, completed=False, terminal=end,
                    reason='no started task or no terminal event'), [], np.empty((0, 2))
    (bag,) = (run/'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        beams = read_topic(db, old.SONAR, LaserScan)
        truth = read_topic(db, '/bluerov2/odometry', Odometry)
        stop = next((e for e in events if e['event'] == 'sonar_standoff_requested'), None)
        commands = read_topic(db, '/bluerov2/thruster_manager/input_stamped', WrenchStamped) if stop else []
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
        cover = counts_in_window(hits, row['support_first_ns'], row['support_last_ns'])
        acoustic.append(dict(task_s=(row['moving_ns']-origin)/NS, pair=[row['reference_id'],row['moving_id']],
                             confirmed_bins=cover, both_structures=all(v >= 3 for v in cover.values()),
                             native=decisions.get((row['reference_ns'], row['moving_ns']),
                                                  {'decision': 'NOT_OBSERVED'})))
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
    summary = dict(run=run.name, completed=end['event']=='task_finished', terminal=end,
                   truth_use='offline geometry evaluation only; no sonar, estimator or control input',
                   task_s=(terminal-origin)/NS, assessed_beams=len(hits),
                   confirmed_pillar_beams=dict(Counter(r['confirmed_target'] for r in hits if r['confirmed_target'])),
                   both_pillars_traversals=sum(r['both_structures'] for r in grouped), traversals=grouped,
                   both_pillars_accepted_packets=sum(r['both_structures'] for r in acoustic),
                   accepted_task_packets=acoustic, minimum_center_clearance_m=clear,
                   admitted_native_packets=sum(r['native']['decision'] == 'FACTOR' for r in acoustic),
                   actual_horizontal_extent_m=np.ptp(relative_path, axis=0).tolist() if len(path) else None,
                   stop_observation=stopping_observation(stamps, xyz, stop, terminal, commands) if stop else None)
    return summary, hits, relative_path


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
    summary, hits, path = audit(args.run.resolve())
    out.mkdir(parents=True, exist_ok=False)
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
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
