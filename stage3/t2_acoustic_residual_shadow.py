"""Audit introduced acoustic/position disagreement, using native logs only."""

import argparse
import json
from math import hypot, isfinite
from pathlib import Path
import re


POST_GATE_SIGMA = 2.0
REQUIRED_CONSECUTIVE = 2
NS = 1_000_000_000
LINE = re.compile(r'\[STAGE2_RELATIVE_XY_(FACTOR|POST|POST_INVALID|REJECT|PROBE)\] (.+)')


def acoustic_rows(lines):
    """Associate each posterior with the preceding factor on the same frame."""
    rows = {}
    for line in lines:
        match = LINE.search(line)
        if not match:
            continue
        kind, payload = match.groups()
        fields = dict(word.split('=', 1) for word in payload.split() if '=' in word)
        ref, mov, available, frame = (int(fields[k]) for k in
                                     ('reference_ns', 'moving_ns', 'available_ns', 'frame_ns'))
        key = ref, mov
        if not 0 < ref < mov <= available or (kind != 'REJECT' and available > frame):
            raise ValueError(f'noncausal acoustic record {kind} for {key}')
        first, last = ref, mov
        delta = None
        if kind != 'REJECT':
            first, last = (int(fields[k]) for k in ('source_first_ns', 'source_last_ns'))
            if not 0 < first <= ref < mov <= last <= available:
                raise ValueError(f'noncausal acoustic support for {key}')
            x, y, sigma = (float(fields[k]) for k in ('dx_m', 'dy_m', 'sigma_m'))
            if not (all(map(isfinite, (x, y, sigma))) and sigma > 0):
                raise ValueError(f'invalid acoustic measurement for {key}')
            delta = x, y, sigma
        identity = (available, frame, first, last, delta)
        if kind in ('POST', 'POST_INVALID') and key in rows:
            row = rows[key]
            if row['kind'] != 'FACTOR' or row['posterior'] is not None:
                raise ValueError(f'duplicate or conflicting decision for {key}')
            if identity != row['identity']:
                raise ValueError(f'posterior and factor timing or measurement differ for {key}')
            row['posterior'] = kind
            if kind == 'POST':
                a, b = (float(fields[k]) for k in ('predicted_x_m', 'predicted_y_m'))
                error = hypot(x-a, y-b)
                if not isfinite(error/sigma):
                    raise ValueError(f'invalid acoustic posterior for {key}')
                row['error_m'] = error
            continue
        if key in rows:
            raise ValueError(f'duplicate or conflicting decision for {key}')
        if kind == 'POST':
            raise ValueError(f'posterior without earlier factor for {key}')
        rows[key] = dict(kind=kind, identity=identity, posterior=None, error_m=None)
    return rows


def audit(lines, start_ns, end_ns):
    """Score only task-supported observations available by the end of the task."""
    if not 0 < start_ns < end_ns:
        raise ValueError('need an ordered task clock window')
    records, first_warning = [], None
    streak = excluded = observed = 0
    previous_frame = 0
    for (ref, mov), row in acoustic_rows(lines).items():
        available, frame, first, last, delta = row['identity']
        if frame < previous_frame:
            raise ValueError('native attachment frames out of order')
        previous_frame = frame
        if not start_ns <= first <= last <= frame <= end_ns:
            excluded += 1
            continue
        error = row['error_m']
        sigma = delta[2] if delta else None
        z = error / sigma if error is not None else None
        if z is None:
            state, streak = 'unknown', 0
        else:
            observed += 1
            if z > POST_GATE_SIGMA:
                state, streak = 'above_threshold', streak+1
            else:
                state, streak = 'at_or_below_threshold', 0
        record = dict(reference_ns=ref, moving_ns=mov, available_ns=available, frame_ns=frame,
                      source_first_ns=first, source_last_ns=last,
                      task_s=(frame-start_ns)/NS, decision=row['kind'], posterior=row['posterior'],
                      error_m=error, sigma_m=sigma, normalized_error=z, observation=state,
                      consecutive_large=streak)
        if first_warning is None and streak >= REQUIRED_CONSECUTIVE:
            first_warning = record
        records.append(record)
    last_observed = next((r['frame_ns'] for r in reversed(records) if r['error_m'] is not None), None)
    state = ('warning_detected' if first_warning else
             'no_warning_observed' if observed else 'unknown')
    return dict(mode='offline shadow only', status=state, start_ns=start_ns, end_ns=end_ns,
                gate_sigma=POST_GATE_SIGMA, gate_consecutive=REQUIRED_CONSECUTIVE,
                observations=observed, excluded_records=excluded, first_warning=first_warning,
                last_observed_frame_ns=last_observed,
                unobserved_suffix_s=(end_ns-last_observed)/NS if last_observed is not None else None,
                records=records)


def task_window(pilot_lines):
    events = [json.loads(line) for line in pilot_lines]
    start = next(e['source_ns'] for e in events if e['event'] == 'task_started')
    end = next(e['source_ns'] for e in events
               if e['event'] in ('task_finished', 'run_failed') and e['source_ns'] > start)
    return start, end


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help='capture directory providing the pilot task window')
    parser.add_argument('--native-log', type=Path, help='replay node log, defaults to capture run.log')
    args = parser.parse_args()
    log = args.native_log or args.capture/'run.log'
    try:
        with (args.capture/'pilot.jsonl').open() as pilot:
            window = task_window(pilot)
        with log.open() as native:
            report = audit(native, *window)
    except (ValueError, KeyError, OSError, StopIteration) as exc:
        parser.exit(2, f'{parser.prog}: cannot audit acoustic residuals: {exc or "missing task window"}\n')
    report.update(capture=str(args.capture), native_log=str(log))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
