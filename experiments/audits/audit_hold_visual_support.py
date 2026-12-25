"""Audit SVIn2 per-eye visual observations from an existing hold run's native trace."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from statistics import median

from audit_hold_latency import choose_window, read_jsonl


PHASES = ('propagated', 'associated', 'optimized')
TRACE = '[STAGE2_VIO_STATE] '
MISSING = '[STAGE2_VIO_STATE_MISSING] '


@dataclass(frozen=True)
class Support:
    frame_id: int
    kp_left: int
    kp_right: int
    matched_left: int
    matched_right: int

    def __post_init__(self):
        if (min(self.frame_id, self.kp_left, self.kp_right, self.matched_left, self.matched_right) < 0
                or self.matched_left > self.kp_left or self.matched_right > self.kp_right):
            raise ValueError('invalid per-eye counts')


def read_native_trace(path):
    observations, counts = {}, Counter()
    candidates, missing, conflicts = set(), set(), set()
    with path.open(errors='replace') as stream:
        for line in stream:
            marker = TRACE if TRACE in line else MISSING if MISSING in line else None
            if marker is None:
                continue
            counts['marker_lines'] += 1
            fields = dict(field.split('=', 1) for field in line.split(marker, 1)[1].split() if '=' in field)
            try:
                phase, stamp = fields['phase'], int(fields['frame_ns'])
                if phase not in PHASES or stamp <= 0:
                    raise ValueError('invalid phase or frame stamp')
                candidates.add(stamp)
                key = stamp, phase
                if marker == MISSING:
                    missing.add(key)
                    continue
                support = Support(*(int(fields[name]) for name in Support.__dataclass_fields__))
            except (KeyError, ValueError):
                counts['invalid_marker_lines'] += 1
                continue
            if key in observations:
                if observations[key] == support:
                    counts['duplicate_observation_lines'] += 1
                else:
                    conflicts.add(key)
            else:
                observations[key] = support
    for key in conflicts:
        del observations[key]
    return observations, candidates, missing, conflicts, counts


def describe(values):
    ordered = sorted(values)
    if not ordered:
        return dict(n=0)

    def percentile(p):
        rank = p * (len(ordered) - 1)
        i, j = math.floor(rank), math.ceil(rank)
        return ordered[i] + (rank - i) * (ordered[j] - ordered[i])

    return dict(n=len(ordered), min=ordered[0], p10=percentile(.10), median=median(ordered),
                p95=percentile(.95), max=ordered[-1])


def phase_stats(rows, threshold):
    return dict(
        **{name: describe(getattr(row, name) for row in rows)
           for name in ('kp_left', 'kp_right', 'matched_left', 'matched_right')},
        left_below_floor=sum(row.matched_left < threshold for row in rows),
        right_below_floor=sum(row.matched_right < threshold for row in rows),
        either_eye_below_floor=sum(min(row.matched_left, row.matched_right) < threshold for row in rows),
        either_eye_zero=sum(min(row.matched_left, row.matched_right) == 0 for row in rows),
    )


def exact_controller_matches(events, observations, inside, threshold):
    # Dedupe held poses by their estimate's source stamp, not controller tick.
    rows = [row for row in events if row.get('event') == 'hold_sample'
            and type(row.get('source_ns')) is int and inside(row['source_ns'])]
    # A legacy/synthetic row without provenance is reported but not joined.
    ns = [row['pose_stamp_ns'] for row in rows if row.get('feedback_source') == 'svin2'
          and type(row.get('pose_stamp_ns')) is int and 0 < row['pose_stamp_ns'] <= row['source_ns']]
    stamps = set(ns)
    optimized = {s: observations[s, 'optimized'] for s in stamps if (s, 'optimized') in observations}
    return dict(hold_sample_ticks=len(rows), svin2_valid_pose_ticks=len(ns),
                unique_svin2_pose_stamps=len(stamps),
                exact_optimized_unique_pose_stamps=len(optimized),
                exact_optimized_ticks=sum(t in optimized for t in ns),
                exact_optimized_poses_outside_window=sum(not inside(t) for t in optimized),
                unmatched_svin2_pose_stamps=sorted(stamps - optimized.keys()),
                matched_optimized_support=phase_stats(optimized.values(), threshold))


def audit(run, window='whole', seconds=None, min_matched_per_eye=10, include_frames=False):
    if min_matched_per_eye < 1:
        raise ValueError('minimum matched observations per eye must be positive')
    if seconds is not None and (not math.isfinite(seconds) or seconds <= 0):
        raise ValueError('seconds must be finite and positive')
    run = Path(run)
    log_path = run / 'run.log'
    observations, candidates, missing, conflicts, log_counts = read_native_trace(log_path)
    pilot_path = run / 'pilot.jsonl'
    events = list(read_jsonl(pilot_path))
    if window == 'whole' and seconds is None:
        lo = hi = None
        terminal = None
    else:
        lo, hi, terminal = choose_window(events, {}, window, seconds)

    def inside(stamp):
        return lo is None or lo <= stamp <= hi

    source_stamps = sorted(s for s in candidates if inside(s))
    results = {}
    for phase in PHASES:
        rows = [observations[s, phase] for s in source_stamps if (s, phase) in observations]
        results[phase] = dict(
            valid_unique_stamps=len(rows),
            fraction_of_native_trace_stamps=len(rows) / len(source_stamps) if source_stamps else None,
            missing_state_marker_stamps=sum((s, phase) in missing for s in source_stamps),
            conflicting_unique_stamps=sum((s, phase) in conflicts for s in source_stamps),
            **phase_stats(rows, min_matched_per_eye),
        )
    status = ('optimized_observed' if results['optimized']['valid_unique_stamps']
              else 'no_valid_optimized_in_window' if log_counts['marker_lines'] else 'native_trace_not_observed')
    result = dict(
        run=run.name, native_log=str(log_path), pilot_log=str(pilot_path) if pilot_path.is_file() else None,
        status=status, window=dict(phase=window, source_start_ns=lo, source_end_ns=hi, terminal=terminal),
        source_stamps_with_native_trace=len(source_stamps),
        denominator='Unique source stamps seen on any native trace phase in the window, not all captured stereo pairs.',
        min_matched_per_eye_diagnostic=min_matched_per_eye,
        interpretation=('matched_left/right count per-camera observations linked to initialized backend landmarks. '
                        'They are not unique landmarks, verified geometric inliers, or an accuracy/pass criterion. '
                        'Propagated counts can be zero before association; use optimized for pose support. '
                        'An absent trace is unknown support, not zero features.'),
        log_counts=dict(marker_lines=log_counts['marker_lines'], invalid_marker_lines=log_counts['invalid_marker_lines'],
                        duplicate_observation_lines=log_counts['duplicate_observation_lines']),
        phases=results,
        controller=(exact_controller_matches(events, observations, inside, min_matched_per_eye)
                    if pilot_path.is_file() else None),
    )
    if include_frames:
        result['frames'] = [{
            'source_ns': stamp,
            **{phase: asdict(observations[stamp, phase]) for phase in PHASES if (stamp, phase) in observations},
        } for stamp in source_stamps]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--window', choices=('whole', 'prefix', 'task', 'hold'), default='whole',
                        help='select source-time bounds from pilot.jsonl, or use the whole log (default)')
    parser.add_argument('--seconds', type=float, help='optional source-duration cap from the pilot window start')
    parser.add_argument('--min-matched-per-eye', type=int, default=10,
                        help='diagnostic floor for initialized observations only, not an acceptance threshold')
    parser.add_argument('--include-frames', action='store_true', help='also output the per-source-stamp phase counts')
    parser.add_argument('--out', type=Path, help='write to an exclusive new JSON file instead of stdout')
    args = parser.parse_args()
    try:
        result = audit(args.run, args.window, args.seconds, args.min_matched_per_eye, args.include_frames)
        payload = json.dumps(result, indent=2, allow_nan=False) + '\n'
        if args.out:
            with args.out.open('x') as stream:
                stream.write(payload)
        else:
            print(payload, end='')
    except (OSError, ValueError) as err:
        parser.exit(2, f'{parser.prog}: {err}\n')


if __name__ == '__main__':
    main()
