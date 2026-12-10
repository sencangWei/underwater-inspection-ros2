"""Compare the exact T2 replay arms without reading the original ROS bag."""

from bisect import bisect_right
import csv
import json
from math import dist
from pathlib import Path


HERE = Path(__file__).resolve().parent
NS = 10**9


def load(path):
    with (path/'xy.csv').open(newline='') as stream:
        frames = [(int(r['source_ns']), float(r['x_m']), float(r['y_m']), r['fresh_acoustic'] == 'True')
                  for r in csv.DictReader(stream) if r['control_valid'] == 'False']
    summary = json.loads((path/'summary.json').read_text())
    assert len(frames) == summary['samples']
    assert all(a[0] < b[0] for a,b in zip(frames, frames[1:]))
    return frames, summary


def stats(frames, summary, updates):
    score = summary['truth_offline_scoring_only']['causal_xy']
    steps = [dist(a[1:3],b[1:3]) for a,b in zip(frames, frames[1:])]
    event_slots = [i for i, row in enumerate(frames[1:]) if row[0] in updates]
    biggest = max(range(len(steps)), key=steps.__getitem__)
    return {'rms_m': score['full_rms_m'], 'end_error_m': score['final_error_m'],
            'max_step_m': steps[biggest], 'max_at_acceptance_step_m': max(steps[i] for i in event_slots),
            'max_step_dt_s': (frames[biggest+1][0]-frames[biggest][0])/NS}


def support(frames, updates):
    latest_arrivals = list(updates)
    intervals = [b-a for a,b in zip(latest_arrivals,latest_arrivals[1:])]
    maximum_age = max((when-updates[latest_arrivals[i]]) / NS
                      for when, *_ in frames if (i := bisect_right(latest_arrivals,when)-1) >= 0)
    gaps = []
    gap_start = frames[0][0]
    for tick, _, _, fresh in frames:
        if fresh and gap_start is not None:
            gaps.append(tick-gap_start)
            gap_start = None
        elif not fresh and gap_start is None:
            gap_start = tick
    if gap_start is not None:
        gaps.append(frames[-1][0]-gap_start)
    return {'factors': len(updates), 'max_internal_update_gap_s': max(intervals)/NS,
            'max_support_age_after_first_update_s': maximum_age,
            'max_stale_span_including_start_s': max(gaps, default=0)/NS,
            'fresh_count': sum(row[3] for row in frames)}


def compare(record, arm):
    path = HERE/f't2-{record}-{arm}'
    velocity = path.with_name(path.name+'-velocity-only')
    abrupt = path.with_name(path.name+'-delayed-map')
    no_truth = path.with_name(path.name+'-no-truth')
    log = (path/'acoustic_events.jsonl').read_bytes()
    assert all((p/'acoustic_events.jsonl').read_bytes() == log for p in (velocity, abrupt, no_truth))
    assert (path/'xy.csv').read_bytes() == (no_truth/'xy.csv').read_bytes()
    updates = {row['source_ns']: row['moving_ns'] for line in log.splitlines()
               if (row := json.loads(line))['event'] == 'accepted'}
    assert len(updates) == int(arm), 'one update per source tick in these fixtures'
    modes = {name: load(folder) for name,folder in [('velocity_only',velocity), ('delayed_map',abrupt),
                                                   ('continuous_map',path)]}
    assert all(len({(row[0],row[3]) for row in synchronized}) == 1
               for synchronized in zip(*(frames for frames,_ in modes.values()),strict=True))
    reference, _ = modes['continuous_map']
    first = next(iter(updates))
    for frames,_ in modes.values():
        assert all(a == b for a,b in zip(reference,frames) if a[0] < first)
    return {'support': support(reference,updates), 'truth_off_output_byte_identical': True,
            'modes': {name: stats(*detail,updates) for name,detail in modes.items()}}


def extra_factor_prefix(record):
    paths = [HERE/f't2-{record}-{count}' for count in ('10','11')]
    def identities(folder):
        return {(r['source_ns'],r['reference_ns'],r['moving_ns'],r['available_ns'])
                for line in (folder/'acoustic_events.jsonl').read_bytes().splitlines()
                if (r := json.loads(line))['event']=='accepted'}
    prior, extra = map(identities,paths)
    assert prior < extra and len(extra-prior) == 1
    cutoff = next(iter(extra-prior))[0]
    before, after = [[row for row in load(p)[0] if row[0] < cutoff] for p in paths]
    assert before == after
    return {'extra_factor_arrival_source_ns': cutoff, 'unchanged_prefix_samples': len(before)}


if __name__ == '__main__':
    cases = {f'{n}-{arm}': compare(n,arm) for n in ('01','04') for arm in ('10','11')}
    for n in ('01','04'):
        cases[f'{n}-11']['extra_factor_causality'] = extra_factor_prefix(n)
    print(json.dumps(cases,indent=2,allow_nan=False))
