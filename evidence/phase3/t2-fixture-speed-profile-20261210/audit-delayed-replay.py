"""Verify delayed-replay A/B from recorded CSVs and admission logs. No truth read."""

import csv
from hashlib import sha256
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
NS = 1_000_000_000


def read_arm(directory, start):
    path = directory / 'xy.csv'
    rows = list(csv.DictReader(path.open()))
    ticks = [int(r['source_ns']) for r in rows]
    if any(a >= b for a, b in zip(ticks, ticks[1:])):
        raise ValueError(f'{directory.name}: causal output timestamps must advance')
    if any(r['control_valid'] != 'False' for r in rows):
        raise ValueError(f'{directory.name}: offline branch granted control')
    pos = [(float(r['x_m']), float(r['y_m'])) for r in rows]
    distances = [math.dist(a, b) for a, b in zip(pos, pos[1:])]
    jump = max(range(len(distances)), key=distances.__getitem__)
    evidence = json.loads((directory / 'summary.json').read_text())
    return rows, {
        'max_sample_step_m': distances[jump],
        'max_sample_step_time_s': (ticks[jump + 1] - start) / NS,
        'max_sample_step_interval_s': (ticks[jump + 1] - ticks[jump]) / NS,
        'trajectory_sha256': sha256(path.read_bytes()).hexdigest(),
        'samples': len(rows),
        'accepted': evidence['accepted'],
        'score_truth_offline_only': evidence['truth_offline_scoring_only']['causal_xy'],
    }


def accepted(directory):
    return [row for row in map(json.loads, (directory / 'acoustic_events.jsonl').read_text().splitlines())
            if row['event'] == 'accepted']


def run():
    cases = {}
    for number in ('01', '04'):
        bag = ROOT / f'cloud-{number}'
        info = json.loads((bag / 'acquisition.json').read_text())
        start = info['first_observed_clock_ns'] + round(info['task_offset_s'] * NS)
        output = {}
        for tag in ('048', '048-bounded-yaw'):
            velocity = bag.with_name(bag.name + '-' + tag + '-inertial')
            delayed = bag.with_name(bag.name + '-' + tag + '-delayed')
            no_truth = delayed.with_name(delayed.name + '-no-truth')
            if accepted(velocity) != accepted(delayed):
                raise ValueError(f'{delayed.name}: two trajectories do not use the same accepted factors')
            if (delayed / 'xy.csv').read_bytes() != (no_truth / 'xy.csv').read_bytes():
                raise ValueError(f'{delayed.name}: truth scoring changed the trajectory')
            local_rows, a = read_arm(velocity, start)
            delayed_rows, b = read_arm(delayed, start)
            if [r['source_ns'] for r in local_rows] != [r['source_ns'] for r in delayed_rows]:
                raise ValueError(f'{delayed.name}: different output source-time support')
            output[tag] = {
                'velocity_only': a, 'map_delayed': b,
                'same_accepted_measurements': True,
                'delayed_output_identical_without_truth_scoring': True,
            }
            if tag == '048':
                baseline = delayed_rows
                continue
            factors = map(json.loads, (bag.with_name(bag.name + '-' + tag) /
                                      'staged-registrations.jsonl').read_text().splitlines())
            event, = (e for e in factors if e.get('status') == 'accepted' and e.get('conditioned_on_imu_rotation'))
            arrival = event['decision_clock_ns']
            if [r['source_ns'] for r in baseline] != [r['source_ns'] for r in delayed_rows]:
                raise ValueError(f'{delayed.name}: different source-time support after adding the factor')
            before = [(u, v) for u, v in zip(baseline, delayed_rows) if int(v['source_ns']) < arrival]
            first_changed = next(int(v['source_ns']) for u, v in zip(baseline, delayed_rows) if u != v)
            if not all(u == v for u, v in before) or first_changed < arrival:
                raise ValueError(f'{delayed.name}: added factor changed a published past state')
            output['added_middle_factor_causality'] = {
                'decision_source_ns': arrival,
                'first_changed_source_ns': first_changed,
                'identical_prearrival_samples': len(before),
            }
        cases[number] = output
    print(json.dumps(cases, indent=2, allow_nan=False))


if __name__ == '__main__':
    run()
