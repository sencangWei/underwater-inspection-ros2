"""Check a T2 physical revisit against recorded truth, offline evaluation only."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation

from t2_planar_sonar_map import NS, read_timeline, read_topic, source_ns
from t2_revisit_reference import KNOTS, reference


def trajectory_clock(stamps, start, events, end):
    """Reconstruct the pilot reference time, including a still-open pause."""
    pauses = []
    paused = None
    for e in events:
        if e['event'] == 'tracking_loss':
            paused = e['source_ns']
        elif e['event'] == 'tracking_resumed' and paused is not None:
            pauses.append((paused, e['source_ns']))
            paused = None
    if paused is not None:
        pauses.append((paused, end))
    elapsed = np.asarray(stamps, dtype=np.int64) - start
    for a, b in pauses:
        elapsed -= np.clip(stamps-a, 0, b-a)
    return elapsed/NS, pauses


def measured_holds(poses, elapsed, selected):
    def record(ini, end):
        current = poses[(elapsed >= ini) & (elapsed <= end) & selected]
        if not len(current):
            return None
        xy = np.median(current[:, :2], axis=0)
        yaw = np.arctan2(np.sin(current[:, 3]).mean(), np.cos(current[:, 3]).mean())
        extent = np.linalg.norm(current[:, :2]-xy, axis=1)
        return dict(sample_count=len(current), xy_m=xy.tolist(), yaw_deg=float(np.degrees(yaw)),
                    horizontal_spread_p95_m=float(np.percentile(extent, 95)))

    # Use the final 2.5 s of the two holds, leaving settling time.
    entry = record(KNOTS[2, 0]-2.5, KNOTS[2, 0])
    turn = record(KNOTS[4, 0]-1.5, KNOTS[4, 0])
    back = record(KNOTS[-1, 0]-2.5, KNOTS[-1, 0])
    def separation(a, b):
        return float(np.linalg.norm(np.subtract(a['xy_m'], b['xy_m']))) if a and b else None
    return dict(entry=entry, turn=turn, return_hold=back,
                departure_m=separation(entry, turn), entry_to_return_m=separation(entry, back))


def audit(run):
    from nav_msgs.msg import Odometry

    events = [json.loads(s) for s in (run/'pilot.jsonl').read_text().splitlines()]
    start = next((e for e in events if e['event'] == 'task_started'), None)
    terminal = next((e for e in events if e['event'] in ('task_finished', 'run_failed')), None)
    if start is None or terminal is None:
        raise ValueError('need a started task and a recorded terminal event')
    lo, hi = start['source_ns'], terminal['source_ns']
    (bag,) = (run/'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        timeline, _ = read_timeline(db)
        source = []
        for m in read_topic(db, '/bluerov2/odometry', Odometry):
            stamp = source_ns(m.header.stamp)
            if lo <= stamp <= hi:
                if m.header.frame_id != 'world_ned':
                    raise ValueError('expected offline world_ned truth only')
                p, q = m.pose.pose.position, m.pose.pose.orientation
                yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
                source.append((stamp, (p.x, p.y, p.z, yaw)))
    t = np.array([row[0] for row in source], dtype=np.int64)
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError('missing or nonmonotonic offline truth')
    pos = np.array([row[1] for row in source])
    elapsed, pauses = trajectory_clock(t, lo, events, hi)
    estimate = np.array([(p.xy[0], p.xy[1], np.nan, p.yaw) if p is not None
                         else (np.nan, np.nan, np.nan, np.nan) for p, _ in map(timeline.at, t)])
    truth_local = pos.copy()
    truth_local[:, :2] -= pos[0, :2]
    estimate[:, :2] -= np.array(start['anchor'][:2])
    refs = np.array([reference(np.asarray(start['anchor']), tick) for tick in elapsed])
    refs[:, :2] -= np.array(start['anchor'][:2])
    status = Counter()
    for line in (run/'feedback.jsonl').read_text().splitlines():
        row = json.loads(line)
        if (row.get('event') == 'snapshot' and lo <= row['source_clock_ns'] <= hi
                and not row.get('horizontal_valid')):
            status[row['reason']] += 1
    summary = dict(case='T2', run=run.name, completed=terminal['event']=='task_finished',
                   terminal=terminal, time_s=(hi-lo)/NS, truth_role='evaluation only; no feedback or mapping input',
                   controller_pauses=len(pauses), controller_pause_seconds=sum(b-a for a,b in pauses)/NS,
                   invalid_feedback_polls=dict(status),
                   measured_physical=measured_holds(truth_local, elapsed, np.full(len(t), True)),
                   estimated=measured_holds(estimate, elapsed, np.isfinite(estimate[:, 0])))
    return t, elapsed, truth_local, estimate, refs, summary


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    args = ap.parse_args()
    out = args.run
    t, elapsed, actual, estimate, refs, summary = audit(out.resolve())
    with (out/'revisit-geometry.json').open('x') as f:
        json.dump(summary, f, indent=2, allow_nan=False)
        f.write('\n')
    with (out/'revisit-trajectory.csv').open('x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['source_ns', 'reference_time_s', 'actual_n_eval_m', 'actual_e_eval_m',
                    'estimate_n_m', 'estimate_e_m', 'reference_n_m', 'reference_e_m'])
        for tick, dt, a, b, r in zip(t, elapsed, actual, estimate, refs):
            w.writerow([int(tick), dt, *a[:2], *b[:2], *r[:2]])
    fig, ax = plt.subplots(figsize=(7, 5), layout='constrained')
    for data, label, style in ((refs, 'Reference', '--'), (actual, 'Simulator truth (evaluation only)', '-'),
                               (estimate, 'Admitted SVIn2 estimate', '-')):
        ax.plot(data[:, 1], data[:, 0], style, label=label)
    ax.set(xlabel='East from start (m)', ylabel='North from start (m)', aspect='equal',
           title='T2 fixed-heading revisit – commanded, actual and estimated')
    ax.legend(); ax.grid(alpha=.2)
    fig.savefig(out/'revisit-trajectory.png', dpi=140)
    plt.close(fig)
    print(json.dumps(summary, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
