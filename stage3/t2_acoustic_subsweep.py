"""Offline causal replay of measured, disjoint sweep fragments and prefixes."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_left, bisect_right
import json
from pathlib import Path
import sqlite3
import sys

from run_t2_sector_capture import TOPIC
from score_t2_sector_capture import T2_FIXTURE_SEARCH_SPEED_MPS, biggest_gap, sector_phases
from t2_planar_sonar_map import NS, ROOT, read_topic, source_ns
from t2_sector_warm_start import damping_retry


def contiguous_capture_pair(previous, fragment, consumed, minimum_bins):
    """Return opposite, contiguous measured rows on one common strip."""
    previous = [r for r in previous if r['stamp_ns'] > consumed]
    fragment = [r for r in fragment if r['stamp_ns'] > consumed]
    if not previous or not fragment or previous[-1]['stamp_ns'] > fragment[0]['stamp_ns']:
        return None
    a = {r['bearing_bin'] for r in previous}
    b = {r['bearing_bin'] for r in fragment}
    angles = a & b
    if len(angles) < minimum_bins or len(angles) != max(angles)-min(angles)+1:
        return None
    selected = [[r for r in rows if r['bearing_bin'] in angles] for rows in (previous, fragment)]
    ordering = [r['bearing_bin'] for r in selected[0]]
    if ordering not in (list(range(min(angles), max(angles)+1)), list(range(max(angles), min(angles)-1, -1))):
        return None
    if [r['bearing_bin'] for r in selected[1]] != ordering[::-1]:
        return None
    return (min(angles), max(angles)), selected


def timed_candidate(first, last, clock, imu, pressure, imu_ticks, pressure_ticks):
    """Require exact measured motion brackets and the source clock at consumption."""
    from ping360_stream import describe

    doc = describe(first, last)
    end = doc['support_last_ns']
    ii, pi = bisect_left(imu_ticks, end), bisect_left(pressure_ticks, end)
    if ii == len(imu) or pi == len(pressure):
        return None
    ready = max(end, imu_ticks[ii], pressure_ticks[pi], clock)
    start = doc['native_start_ns']
    i0 = bisect_right(imu_ticks, start)-1
    p0 = bisect_right(pressure_ticks, start)-1
    if i0 < 0 or p0 < 0:
        return None
    motion = imu[i0:ii+1]
    power = list(zip(pressure_ticks[p0:pi+1], pressure[p0:pi+1]))
    return first, last, dict(doc, available_ns=ready, submitted_clock_ns=ready), motion, power


def measured_prefix_events(earlier, prefix, minimum_bins, first_tick, stop_tick):
    """Emit only measured prefixes within a half-open clock interval."""
    for width in range(minimum_bins, len(prefix), 4):
        closing = prefix[width-1]['stamp_ns']
        if first_tick <= closing < stop_tick:
            yield closing, 'partial', (earlier, prefix[:width], 'measured_reversing_prefix')


def acoustic_freshness(rows, start, end, age_ns, minimum_updates):
    """Measure only source-time sonar freshness, not estimator/ROS health."""
    spans = []
    for i, row in enumerate(rows):
        if i + 1 < minimum_updates:
            continue
        next_ready = rows[i+1]['decision_clock_ns'] if i+1 < len(rows) else end
        a = max(start, row['decision_clock_ns'])
        b = min(end, next_ready, row['moving_ns']+age_ns)
        if a >= b:
            continue
        if spans and a <= spans[-1][1]:
            spans[-1][1] = b
        else:
            spans.append([a, b])
    covered = sum(b-a for a, b in spans)
    holes = [a-b for b, a in zip([start, *[b for _, b in spans]], [*[a for a, _ in spans], end])]
    return dict(fresh_s=covered/NS, diagnostic_window_s=(end-start)/NS,
                fresh_fraction=covered/(end-start), max_uncovered_s=max(holes)/NS,
                intervals_ns=spans)


def stale_recovery_due(accepted, ready_ns, age_ns):
    """Recover an expired measurement, not startup or a still-supported track."""
    return bool(accepted and ready_ns-accepted[-1]['moving_ns'] > age_ns)


def replay(capture, baseline, out, *, rolling=False, whole_task=False, stale_recovery=False):
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import FluidPressure, Imu, LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    from ping360_stream import evaluate, fit, old
    from t2_acoustic_inertial_shadow import MAX_ACOUSTIC_AGE
    from t2_causal_xy import MIN_DISJOINT_UPDATES

    if whole_task and not rolling:
        raise ValueError('whole-task prefixes require rolling mode')
    if stale_recovery and not whole_task:
        raise ValueError('stale recovery requires whole-task rolling prefixes')
    if out.exists():
        raise ValueError("use a new output directory")
    settings = json.loads((capture/'acquisition.json').read_text())
    start = settings['first_observed_clock_ns']+round(settings['task_offset_s']*NS)
    end = start+round(settings['task_duration_s']*NS)
    if not settings.get('staged_sector_changes'):
        raise ValueError('requires the recorded staged scan schedule')
    bag, = (capture/'raw').glob('*.db3')
    with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro', uri=True) as db:
        imu = read_topic(db, TOPIC+'/imu', Imu)
        pressure = read_topic(db, TOPIC+'/pressure', FluidPressure)
        clocks = [source_ns(m.clock) for m in read_topic(db, '/clock', Clock)]
        scans = read_topic(db, TOPIC+'/staged/last_beam', LaserScan)
    if not scans or any(m.header.frame_id != 't2_sector_fixture/msis_staged' for m in scans):
        raise ValueError('expected measured staged scan frame')
    for m in scans:
        m.header.frame_id = 'bluerov2/msis'
    is_short_range = bool(settings.get('fixture_short_range_experiment'))
    if is_short_range:
        from t2_short_range_beam import BINS, MIN_M, MAX_M, short_rows

        grid = settings['fixture_short_range_experiment']
        if grid['native_bins'] != BINS or grid['ranges_m'] != [MIN_M, MAX_M]:
            raise ValueError('capture does not use the measured short-range fixture grid')
        beams = short_rows(old, scans)
    else:
        beams = old.native_rows(scans)
    phases = sector_phases(beams, settings['sectors']['staged'], settings['staged_sector_changes'])
    imu_ticks = [source_ns(m.header.stamp) for m in imu]
    pressure_ticks = [source_ns(m.header.stamp) for m in pressure]
    unmodified = [
        row for row in map(json.loads, (baseline/'staged-registrations.jsonl').read_text().splitlines())
        if row.get('status') == 'accepted' and row['decision_clock_ns'] <= end
    ]
    base_origins = json.loads((baseline/'summary.json').read_text())
    if base_origins['task_start_ns'] != start or base_origins['task_end_ns'] != end:
        raise ValueError('baseline and bag have different task clocks')
    lever, basis = old.mount(capture)
    # One fallback per known switch plus optional rolling prefixes. No
    # retrospective optimization over accepted candidate schedules.
    events = [(row['decision_clock_ns'], 'full', row) for row in unmodified]
    for index, ((lo, hi), rows) in enumerate(phases):
        legs, _ = old.select_traversals(rows, lo, hi)
        switch = (settings['staged_sector_changes'][index]['requested_source_ns']
                  if index < len(phases)-1 else None)
        if switch is not None and legs and legs[-1][0]['status'] == 'native_ready':
            last_leg = legs[-1][1]
            fragment = [r for r in rows if r['stamp_ns'] >= last_leg[-1]['stamp_ns']]
            if len(fragment) > 1:
                events.append((switch, 'partial', (last_leg, fragment, 'measured_switch_fragment')))
        if rolling:
            minimum = old.HI-old.LO+1
            first_tick, stop_tick = (start, end) if whole_task else (start+15*NS, start+29*NS)
            moves = [right[1] for right in legs[1:]]
            if legs:
                moves.append([r for r in rows if r['stamp_ns'] >= legs[-1][1][-1]['stamp_ns']])
            for (meta, earlier), prefix in zip(legs, moves):
                if meta['status'] != 'native_ready':
                    continue
                events.extend(measured_prefix_events(earlier, prefix, minimum, first_tick, stop_tick))
    result = []
    attempts = []
    consumed = 0
    policy = fit.POLICY
    fit.POLICY = dict(policy, maximum_horizontal_speed_mps=T2_FIXTURE_SEARCH_SPEED_MPS)
    try:
        for clock, kind, payload in sorted(events, key=lambda value: (value[0], value[1])):
            if kind == 'full':
                if payload['support_first_ns'] > consumed:
                    result.append(dict(payload, subsweep_source='full_baseline'))
                    consumed = payload['support_last_ns']
                else:
                    attempts.append(dict(status='skipped', reason='already_spent_raw_beam_support',
                                         decision_clock_ns=clock, subsweep_source='full_baseline'))
                continue
            earlier, fragment, origin = payload
            pair = contiguous_capture_pair(earlier, fragment, consumed, old.HI-old.LO+1)
            if pair is None:
                attempts.append(dict(status='rejected', reason='no_frozen_size_disjoint_strip',
                                     decision_clock_ns=clock, previous_beams=len(payload[0]),
                                     fragment_beams=len(payload[1]), consumed_until_ns=consumed))
                continue
            sector, stripped = pair
            legs = [old.select_traversals(rows,*sector)[0] for rows in stripped]
            if any(len(leg)!=1 or leg[0][0]['status'] != 'native_ready' for leg in legs):
                attempts.append(dict(status='rejected', reason='invalid_measured_strip', decision_clock_ns=clock))
                continue
            pair = timed_candidate(legs[0][0],legs[1][0],clock,imu,pressure,imu_ticks,pressure_ticks)
            if pair and whole_task and pair[2]['reference_ns'] < start:
                attempts.append(dict(status='not_emitted', reason='outside_task_anchor_window',
                                     decision_clock_ns=clock, reference_ns=pair[2]['reference_ns']))
                continue
            tick = bisect_left(clocks,pair[2]['available_ns']) if pair else len(clocks)
            if tick==len(clocks) or clocks[tick]>end:
                attempts.append(dict(status='rejected', reason='no_task_available_motion_bracket', decision_clock_ns=clock))
                continue
            # Do not let a fallback pre-empt a regular full result while its closing bracket is pending.
            ready = clocks[tick]
            if ((result and ready <= result[-1]['decision_clock_ns'])
                    or any(clock < stamp <= ready and item=='full' for stamp,item,_ in events)):
                attempts.append(dict(status='rejected', reason='full_result_already_due', decision_clock_ns=ready))
                continue
            if stale_recovery and not stale_recovery_due(result,ready,MAX_ACOUSTIC_AGE):
                attempts.append(dict(status='not_emitted', reason='acoustic_recovery_not_due', decision_clock_ns=ready))
                continue
            def damped(data, dt, yaw, **options):
                return damping_retry(fit, fit.fit(data, dt, yaw, **options), data, dt, yaw, **options)
            answer = evaluate((*pair, consumed),lever,basis,sector=sector,fast_surfels=True,velocity_fitter=damped)
            answer.update(decision_clock_ns=ready, subsweep_source=origin, measured_strip_bins=sector)
            attempts.append(answer)
            if answer['status']=='accepted':
                result.append(answer)
                consumed=answer['support_last_ns']
    finally:
        fit.POLICY = policy
    for a,b in zip(result, result[1:]):
        if not (a['support_last_ns'] < b['support_first_ns'] and a['decision_clock_ns'] < b['decision_clock_ns']):
            raise AssertionError('emitted raw support overlaps or arrival order regresses')
    def metrics(rows):
        mid_start, mid_end = start+15*NS, min(start+29*NS,end)
        return {'available_in_task':len(rows),
                'longest_gap_s':biggest_gap([r['decision_clock_ns'] for r in rows], start, end),
                'decision_times_s':[(r['decision_clock_ns']-start)/NS for r in rows],
                'task_acoustic_freshness':acoustic_freshness(rows,start,end,MAX_ACOUSTIC_AGE,MIN_DISJOINT_UPDATES),
                'middle_acoustic_freshness':(acoustic_freshness(rows,mid_start,mid_end,
                    MAX_ACOUSTIC_AGE,MIN_DISJOINT_UPDATES) if mid_start < mid_end else None)}
    summary = {'scope':'causal fixture-only audit; no truth input; no controller',
               'capture':str(capture), 'baseline_score':str(baseline), 'rolling_prefixes':rolling,
               'whole_task_prefixes':whole_task, 'task_only_support':base_origins.get('task_only_support',False),
               'beam_grid':'short_range_native' if is_short_range else 'frozen_native',
               'start_ns':start, 'end_ns':end, 'baseline':metrics(unmodified), 'candidate':metrics(result),
               'attempts':attempts, 'packets':result}
    if stale_recovery:
        summary['stale_recovery_age_ns'] = MAX_ACOUSTIC_AGE
    out.mkdir(parents=True)
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    return summary


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    for arg in ('capture','baseline','out'):
        cli.add_argument(arg,type=Path)
    cli.add_argument('--rolling', action='store_true', help='also test middle-interval measured reversing prefixes')
    cli.add_argument('--whole-task', action='store_true', help='test rolling prefixes outside the middle interval too')
    cli.add_argument('--stale-recovery', action='store_true', help='try measured prefixes only after acoustic support expires')
    a=cli.parse_args()
    if a.whole_task and not a.rolling:
        cli.error('--whole-task requires --rolling')
    if a.stale_recovery and not a.whole_task:
        cli.error('--stale-recovery requires --whole-task')
    s=replay(a.capture.resolve(),a.baseline.resolve(),a.out.resolve(),rolling=a.rolling,whole_task=a.whole_task,
             stale_recovery=a.stale_recovery)
    print(json.dumps({key:s[key] for key in ('baseline','candidate')}, indent=2))
