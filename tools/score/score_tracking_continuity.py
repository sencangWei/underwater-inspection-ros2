"""Continuity metrics adapted from FLS target-tracking evaluation.

Uses pilot tracking_loss/tracking_resumed events to report availability,
loss-event rate, mean observed capture/loss durations, and reacquisition. It is
not a geometric capture@tolerance metric: no target range is assumed.
"""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path


NS = 1_000_000_000


def score_run(run):
    events = []
    for line in (run/'pilot.jsonl').read_text().splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        if row.get('event') in ('task_started', 'task_finished', 'run_failed',
                                'tracking_loss', 'tracking_resumed'):
            events.append(row)
    start = next((r['source_ns'] for r in events if r['event'] == 'task_started'), None)
    end = next((r['source_ns'] for r in events if r['event'] in ('task_finished', 'run_failed')), None)
    if start is None or end is None or end <= start:
        raise ValueError(f'{run}: missing task boundaries')
    points = []
    for row in events:
        t = row['source_ns']
        if row['event'] in ('tracking_loss', 'tracking_resumed') and start <= t < end:
            points.append((t, row['event']))
    # Ignore an initial loss stamped exactly at task start when counting
    # captured->lost transitions, but keep it in lost-time accounting.
    points.sort(key=lambda item: item[0])
    lost = False
    lost_since = None
    transitions = 0
    captured_intervals = []
    capture_since = start
    loss_indices = []
    for t, kind in points:
        if kind == 'tracking_loss':
            if not lost:
                if t > start:
                    captured_intervals.append(('lost', t - capture_since))
                    transitions += 1
                lost = True
                lost_since = t
        elif kind == 'tracking_resumed':
            if lost:
                loss_duration = t - lost_since
                loss_indices.append((lost_since, loss_duration, True))
                lost = False
                capture_since = t
    if lost:
        loss_indices.append((lost_since, end - lost_since, False))
    else:
        captured_intervals.append(('censored', end - capture_since))
    # Merge adjacent loss/resume pairs into observed capture intervals.
    capture_runs = []
    cursor = start
    is_captured = True
    for loss_start, duration, recovered in loss_indices:
        capture_end = max(cursor, loss_start)
        if capture_end > cursor:
            capture_runs.append(capture_end - cursor)
        cursor = loss_start if not recovered else loss_start + duration
        if not recovered:
            cursor = end
    if cursor < end:
        capture_runs.append(end - cursor)
    lost_time = sum(duration for _, duration, _ in loss_indices)
    duration_s = (end - start) / NS
    completed_losses = [duration for _, duration, recovered in loss_indices if recovered]
    all_losses = [duration for _, duration, _ in loss_indices]
    mttl_values = []
    # Captured intervals that terminate in loss (exclude right-censored tail).
    if loss_indices:
        last_loss_start = max(loss_start for loss_start, _, _ in loss_indices)
        # approximate captured run ending at each transition using event scan
        # (sufficient for pilot event logs with non-overlapping episodes)
        run_start = start
        for loss_start, duration, recovered in loss_indices:
            if loss_start > run_start:
                mttl_values.append(loss_start - run_start)
            run_start = loss_start + duration if recovered else end
    result = dict(
        run=run.name,
        task_duration_s=round(duration_s, 3),
        reported_loss_events=sum(1 for t, k in points if k == 'tracking_loss'),
        reported_recovery_events=sum(1 for t, k in points if k == 'tracking_resumed'),
        captured_to_lost_events=transitions,
        availability=round(1. - lost_time / (end - start), 5),
        loss_event_rate_per_min=round(transitions * 60. / duration_s, 3),
        mean_observed_capture_s=round(float(sum(capture_runs) / len(capture_runs)) / NS, 3) if capture_runs else 0.,
        mean_observed_loss_s=round(float(sum(all_losses) / len(all_losses)) / NS, 3) if all_losses else 0.,
        max_observed_loss_s=round(float(max(all_losses)) / NS, 3) if all_losses else 0.,
        mean_time_to_loss_s=round(float(sum(mttl_values) / len(mttl_values)) / NS, 3) if mttl_values else None,
        reacquisition_rate=round(100. * len(completed_losses) / len(all_losses), 2) if all_losses else 100.,
        mean_reacquisition_s=round(float(sum(completed_losses) / len(completed_losses)) / NS, 3) if completed_losses else None,
        note='pilot tracking status continuity; not geometric target capture at a range tolerance',
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    text = json.dumps([score_run(r) for r in args.runs], indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
