"""Replay a raw-sonar approach veto candidate without publishing any commands."""

import argparse
from collections import Counter
from dataclasses import dataclass
import csv
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np

from t2_planar_sonar_map import NS, ROOT, read_topic


MAX_BEAM_GAP_NS = 60_000_000  # Approximately two native periods at 34 Hz.
MIN_ADJACENT_BEAMS = 3
FORWARD_BINS = 16  # +/- 14.4 degrees is measured on both sides of the T2 sector.
TRIAL_STANDOFF_M = 2.0


@dataclass(frozen=True)
class Trigger:
    stamp_ns: int
    count: int
    range_m: float
    last_bearing_bin: int


class Standoff:
    """Latch on three adjacent supported returns. Missing returns are unknown."""

    def __init__(self, threshold=TRIAL_STANDOFF_M, *, bearing_bounds=(-FORWARD_BINS, FORWARD_BINS)):
        if not np.isfinite(threshold) or threshold <= 0:
            raise ValueError('stand-off threshold must be positive and finite')
        lo, hi = bearing_bounds
        if not -199 <= lo < hi <= 199:
            raise ValueError('expected explicit, ordered native sector bins')
        self.threshold = threshold
        self.bearing_bounds = lo, hi
        self.last = None
        self.streak = 0
        self.trigger = None

    def step(self, row):
        stamp = row['stamp_ns']
        bin_ = row['bearing_bin']
        value = row['range_m']
        previous, self.last = self.last, row
        if previous and stamp <= previous['stamp_ns']:
            raise ValueError('need strict source-beam ordering')
        if self.trigger is not None:
            return 'latched'
        lo, hi = self.bearing_bounds
        if not lo <= bin_ <= hi or value is None or row['status'] != 'accepted_candidate_only':
            self.streak = 0
            return 'unknown'
        if value > self.threshold:
            self.streak = 0
            return 'outside_stop_range_measured'
        adjacent = (previous and stamp - previous['stamp_ns'] <= MAX_BEAM_GAP_NS
                    and abs(bin_ - previous['bearing_bin']) == 1)
        self.streak = self.streak + 1 if adjacent else 1
        if self.streak >= MIN_ADJACENT_BEAMS:
            self.trigger = Trigger(stamp, self.streak, value, bin_)
            return 'would_veto_approach'
        return 'near_candidate'


def pilot_window(run):
    events = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    start = next(e['source_ns'] for e in events if e['event'] == 'task_started')
    stop = next(e for e in events if e['event'] in ('task_finished', 'run_failed') and e['source_ns'] > start)
    return start, stop


def audit(run, threshold):
    from sensor_msgs.msg import LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    from ping360_stream import old

    start, terminal = pilot_window(run)
    end = terminal['source_ns']
    (path,) = (run/'raw').glob('*.db3')
    with sqlite3.connect(path.as_uri()+'?mode=ro', uri=True) as db:
        raw = old.native_rows(read_topic(db, old.SONAR, LaserScan))
    gate = Standoff(threshold)
    records = []
    for beam in raw:
        if start <= beam['stamp_ns'] <= end:
            state = gate.step(beam)
            records.append(dict(task_s=(beam['stamp_ns'] - start)/NS, **beam, shadow_state=state))

    windows = []
    for a in range(0, int((end-start)/NS)+1, 5):
        samples = [r for r in records if a <= r['task_s'] < a+5]
        if samples:
            counts = Counter(x['status'] for x in samples)
            ranges = [x['range_m'] for x in samples if x['range_m'] is not None]
            windows.append(dict(task_s=[a, min(a+5, (end-start)/NS)], total=len(samples),
                                peak_decisions=dict(counts),
                                accepted_range_m_median=float(np.median(ranges)) if ranges else None))
    return dict(
        source=run.name, terminal=terminal, stage='offline shadow only; no truth, calibration or actuation',
        thresholds=dict(standoff_m=threshold, forward_bin_limit=FORWARD_BINS, adjacent_beams=MIN_ADJACENT_BEAMS,
                        max_beam_gap_ms=MAX_BEAM_GAP_NS/1e6),
        source_beams=len(raw), task_beams=len(records), five_second_windows=windows,
        shadow_veto=(dict(task_s=(gate.trigger.stamp_ns-start)/NS, **vars(gate.trigger)) if gate.trigger else None),
        lead_time_before_terminal_s=((end-gate.trigger.stamp_ns)/NS if gate.trigger else None),
    ), records


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('capture', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--standoff-m', type=float, default=TRIAL_STANDOFF_M)
    args = ap.parse_args()
    if not np.isfinite(args.standoff_m) or args.standoff_m <= 0:
        ap.error('--standoff-m must be positive and finite')
    out = args.output
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('use a new output directory')
    report, rows = audit(args.capture.resolve(), args.standoff_m)
    out.mkdir(parents=True, exist_ok=False)
    (out/'summary.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    if rows:
        with (out/'beam-decisions.csv').open('x', newline='') as f:
            w = csv.DictWriter(f, fieldnames=rows[0].keys())
            w.writeheader()
            w.writerows(rows)
    print(json.dumps(report))


if __name__ == '__main__':
    main()
