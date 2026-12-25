"""Break down sealed B0 hold bag latency by exact sensor source stamps."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_left
from collections import Counter
from contextlib import ExitStack, closing
from heapq import merge
import json
import math
from pathlib import Path
import re
import sqlite3
from statistics import median
import struct


NS = 1_000_000_000
MS = 1_000_000
CLOCK = '/clock'
TOPICS = {
    'left': '/bluerov2/stereo/left/image_color',
    'right': '/bluerov2/stereo/right/image_color',
    'native': '/stage2_vio/okvis_odometry',
    'feedback': '/stage2/feedback/odometry',
}
STEREO_LOG = re.compile(
    r'\[(\d+)\.(\d{9})\].*STAGE1_STEREO snapshot=\d+ stamp_ns=(\d+) publish_us=(\d+)')
FIELD = re.compile(r'(\w+)=(\d+(?:\.\d+)?)')
WINDOWS = ('prefix', 'startup', 'task', 'hold', 'whole')
GPU_MARKER = 'STAGE4_STEREO_GPU '
GPU_PHASES = ('draw_begin','readback_submit','fence_ready','readback_done')
GPU_EDGE = tuple(zip(GPU_PHASES,GPU_PHASES[1:])) + (
    (GPU_PHASES[0],GPU_PHASES[-1]), ('draw_begin','readback_begin'), ('readback_begin','readback_submit'))
FEEDBACK_AGE_GATE_NS = 250 * MS


def source_stamp(buf):
    """Read builtin Time at the start of ROS Clock or a standard Header."""
    if len(buf) != 12 or buf[:2] not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('expected a 12-byte ROS CDR clock/header prefix')
    endian = '<' if buf[1] else '>'
    sec, nanosec = struct.unpack_from(endian + 'iI', buf, 4)
    if sec < 0 or nanosec >= NS:
        raise ValueError('invalid ROS clock/header stamp')
    return sec * NS + nanosec


def topic_rows(connections, topic):
    sql = ('SELECT timestamp, substr(data,1,12) FROM messages '
           'WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY timestamp')
    yield from merge(*(db.execute(sql, (topic,)) for db in connections))


def receipt_index(connections, topic, lo, hi):
    samples, duplicates, regressions = {}, 0, 0
    prior = 0
    for rx, raw in topic_rows(connections, topic):
        stamp = source_stamp(raw)
        if stamp <= 0 or not lo <= stamp <= hi:
            continue
        regressions += stamp < prior
        duplicates += stamp in samples
        samples.setdefault(stamp, rx)  # first bag receipt
        prior = stamp
    return samples, dict(unique=len(samples), duplicates=duplicates, source_regressions=regressions)


def mapped_receipt(clock, query):
    """Piecewise /clock interpolation with centred integer arithmetic, no extrapolation."""
    stamps = list(clock)
    mapped = {}
    for t in query:
        i = bisect_left(stamps, t)
        if i < len(stamps) and stamps[i] == t:
            mapped[t] = clock[t]
        elif 0 < i < len(stamps):
            a, b = stamps[i-1:i+1]
            mapped[t] = clock[a] + round((clock[b] - clock[a]) * (t - a) / (b - a))
    return mapped


def stats(values):
    values = sorted(values)
    if not values:
        return dict(n=0)
    rank = .95 * (len(values)-1)
    lo, hi = math.floor(rank), math.ceil(rank)
    p95 = values[lo] + (rank-lo)*(values[hi]-values[lo])
    return dict(n=len(values), median_ms=median(values), p95_ms=p95, min_ms=values[0],
                max_ms=values[-1], negative=sum(x<0 for x in values))


def delays(later, earlier):
    return stats((later[t]-earlier[t])/MS for t in later.keys() & earlier.keys())


def read_jsonl(path):
    if path.is_file():
        with path.open() as stream:
            for line in stream:
                if line.strip():
                    yield json.loads(line)


def choose_window(events, clock, phase, seconds):
    def event_ticks(name):
        return [r['source_ns'] for r in events if r.get('event') == name
                and type(r.get('source_ns')) is int and r['source_ns'] > 0]

    begin = next(iter(event_ticks('run_started')), next(iter(clock), None))
    terminal_events = [r for r in events if r.get('event') in ('task_finished','run_failed','run_finished')
                       and type(r.get('source_ns')) is int and r['source_ns'] > 0]
    terminal = (terminal_events[-1] if phase == 'whole' else terminal_events[0]) if terminal_events else None
    end = terminal['source_ns'] if terminal else next(reversed(clock), None)
    task = next(iter(event_ticks('task_started')), None)
    if phase == 'startup':
        end = task if task is not None else end
    elif phase == 'task':
        begin = task
    elif phase == 'hold':
        begin = next((r['source_ns'] for r in events if r.get('event') == 'hold_sample'
                      and r.get('mode') == 'hold' and type(r.get('source_ns')) is int), None)
    if phase == 'prefix' or seconds is not None:
        if begin is not None and end is not None:
            end = min(end, begin + round((15. if seconds is None else seconds) * NS))
    if begin is None or end is None or end <= begin:
        raise ValueError(f'no positive {phase} window in sealed evidence')
    return begin, end, terminal


def stale_episodes(rows):
    episodes = []
    pending = None
    for row in rows:
        tick, stamp = row['source_clock_ns'], row.get('source_ns')
        if row.get('reason') == 'stale_source_stamp':
            if pending is None:
                pending = dict(start_source_ns=tick, old_sample_ns=stamp,
                               first_age_ms=(tick-stamp)/MS if type(stamp) is int else None,
                               stale_checks=0)
                episodes.append(pending)
            pending['stale_checks'] += 1
        elif pending is not None and row.get('odometry_published') is True:
            pending.update(replacement_source_ns=stamp, replacement_clock_ns=tick,
                           stale_to_replacement_ms=(tick-pending['start_source_ns'])/MS)
            pending = None
    return episodes


def admission_starvation(rows):
    """Age of the previously admitted pose when its next same-epoch replacement arrived."""
    previous, records, incomplete = None, [], 0
    for r in rows:
        if r.get('odometry_published') is not True or r.get('horizontal_valid') is not True:
            continue
        stamp, output = r.get('source_ns'), r.get('output_ns')
        epoch = r.get('clock_map_id')
        if (type(stamp) is not int or type(output) is not int or not 0 < stamp <= output
                or not isinstance(epoch,str) or not epoch):
            previous = None
            incomplete += 1
            continue
        if previous is not None and epoch == previous[0]:
            _, old_stamp, old_output = previous
            if stamp > old_stamp and output >= old_output:
                records.append(dict(previous_source_ns=old_stamp, previous_output_ns=old_output,
                                    replacement_source_ns=stamp, replacement_output_ns=output,
                                    age_before_replacement_ns=output-old_stamp))
        previous = epoch,stamp,output
    slowest = sorted(records, key=lambda r:-r['age_before_replacement_ns'])[:10]
    return dict(
        definition='replacement output_ns minus previous source_ns, consecutive admissions in same epoch; source time',
        age_before_replacement_ms=stats(r['age_before_replacement_ns']/MS for r in records),
        above_250_ms=sum(r['age_before_replacement_ns']>FEEDBACK_AGE_GATE_NS for r in records),
        gate_ms=FEEDBACK_AGE_GATE_NS/MS, admissions_missing_required_provenance=incomplete,
        slowest_intervals=slowest)


def gpu_timings(eyes, conflicts, invalid_lines):
    phases = {f'{a}_to_{b}_ms':stats((v[b]-v[a])/MS for key,v in eyes.items()
                                    if key not in conflicts and a in v and b in v)
              for a,b in GPU_EDGE}
    paired = {}
    for (snapshot,stamp,eye), row in eyes.items():
        if (snapshot,stamp,eye) not in conflicts:
            paired.setdefault((snapshot,stamp),[]).append(row)
    pair_span = [(max(v['readback_done'] for v in p)-min(v['draw_begin'] for v in p))/MS
                 for p in paired.values() if len(p)==2 and
                 all('draw_begin' in v and 'readback_done' in v for v in p)]
    return dict(
        definition='Simulator steady-clock elapsed times, exact snapshot/source stamp/eye; completion observed at poll',
        eyes=len(eyes), complete_eyes=sum(key not in conflicts and all(p in v for p in GPU_PHASES)
                                        for key,v in eyes.items()),
        eye_conflicts=len(conflicts), invalid_lines=invalid_lines,
        phases=phases, stereo_pair_first_draw_to_last_done_ms=stats(pair_span))


def read_traces(path, lo, hi):
    publish_wall, publish_ms, graphics, async_totals = {}, {}, [], []
    gpu, conflicts, invalid_gpu = {}, set(), 0
    if path.is_file():
        with path.open(errors='replace') as stream:
            for line in stream:
                match = STEREO_LOG.search(line)
                if match:
                    sec, ns, stamp, elapsed_us = map(int, match.groups())
                    if lo <= stamp <= hi:
                        publish_wall.setdefault(stamp, sec*NS+ns)
                        publish_ms.setdefault(stamp, elapsed_us/1_000)
                if GPU_MARKER in line:
                    fields = dict(x.split('=',1) for x in line.split(GPU_MARKER,1)[1].split() if '=' in x)
                    try:
                        phase = fields['phase']
                        snapshot, stamp, wall = map(int,(fields['snapshot'],fields['stamp_ns'],fields['wall_mono_ns']))
                        eye = fields['eye']
                        if (phase not in (*GPU_PHASES,'readback_begin')
                                or snapshot < 0 or stamp <= 0 or wall <= 0 or not eye):
                            raise ValueError('invalid GPU trace fields')
                    except (KeyError,ValueError):
                        invalid_gpu += 1
                    else:
                        if lo <= stamp <= hi:
                            key = snapshot,stamp,eye
                            row = gpu.setdefault(key,{})
                            if phase in row and row[phase] != wall:
                                conflicts.add(key)
                            row.setdefault(phase,wall)
                for marker, target in (('STAGE1_GRAPHICS ', graphics),
                                       ('STAGE1_STEREO_ASYNC_TOTAL ', async_totals)):
                    if marker in line:
                        target.append({k:float(v) for k,v in FIELD.findall(line.split(marker,1)[1])})
    return publish_wall, publish_ms, dict(scope='whole log, not restricted to selected source window',
                                          graphics_windows=graphics, stereo_async_camera_totals=async_totals,
                                          stereo_gpu_by_source_stamp=gpu_timings(gpu,conflicts,invalid_gpu))


def audit(run, phase='prefix', seconds=None, label=None):
    run = Path(run).resolve()
    bags = sorted((run/'raw').glob('*.db3'))
    if not bags:
        raise ValueError('missing sealed SQLite bag at raw/*.db3')
    events = list(read_jsonl(run/'pilot.jsonl'))
    with ExitStack() as stack:
        db = [stack.enter_context(closing(sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True)))
              for bag in bags]
        clock, clock_counts = receipt_index(db, CLOCK, 0, float('inf'))
        # A regressed source clock is not a single epoch and must not be interpolated.
        monotonic = not clock_counts['source_regressions']
        lo, hi, terminal = choose_window(events, clock, phase, seconds)
        channels, receipt = {}, {}
        for key, topic in TOPICS.items():
            receipt[key], channels[key] = receipt_index(db, topic, lo, hi)
    left,right,native,feedback = (receipt[k] for k in TOPICS)
    pair = {t:max(left[t],right[t]) for t in left.keys() & right.keys()}
    traced, callback_ms, graphics = read_traces(run/'run.log', lo, hi)
    needed = pair.keys() | native.keys() | feedback.keys() | traced.keys() | {lo,hi}
    mapped = mapped_receipt(clock, needed) if monotonic else {}
    span = (mapped[hi]-mapped[lo])/NS if lo in mapped and hi in mapped else None
    snapshots = [r for r in read_jsonl(run/'feedback.jsonl') if r.get('event')=='snapshot'
                 and type(r.get('source_clock_ns')) is int and lo <= r['source_clock_ns'] <= hi]
    initial = [(r['source_clock_ns']-r['source_ns'])/MS for r in snapshots
               if r.get('odometry_published') is True and type(r.get('source_ns')) is int]
    controller_age = [(r['source_ns']-r['pose_stamp_ns'])/MS for r in events
                      if r.get('event')=='hold_sample' and type(r.get('source_ns')) is int
                      and type(r.get('pose_stamp_ns')) is int and lo <= r['source_ns'] <= hi]
    stale = stale_episodes(snapshots)
    summary_path = run/'summary.json'
    summary = json.loads(summary_path.read_text()) if summary_path.is_file() else {}
    clock_to_pair = {t:(pair[t]-mapped[t])/MS for t in pair.keys() & mapped.keys()}
    slowest = sorted(clock_to_pair, key=lambda t:(-clock_to_pair[t],t))[:10]
    return dict(
        run=run.name, label=label, profile={k:summary.get(k) for k in
          ('case','feedback_source','svin2_sha256','covariance_algorithm','stereo_rate_hz','completed')},
        window=dict(phase=phase, source_start_ns=lo, source_end_ns=hi, terminal=terminal,
                    state_counts=dict(Counter(r.get('mode','unspecified') for r in events
                                      if r.get('event')=='hold_sample' and
                                      type(r.get('source_ns')) is int and lo <= r['source_ns'] <= hi))),
        window_s=(hi-lo)/NS, wall_window_s=span,
        clock=dict(**clock_counts, usable=monotonic and len(clock)>=2 and lo in mapped and hi in mapped,
                   mapped_sim_seconds_per_wall_second=(hi-lo)/NS/span if span and span>0 else None),
        timing_basis='Exact source-stamp joins. Capture wall time approximated by interpolation of recorder /clock receipts. Receipt deltas are not CPU or GPU execution times.',
        bag_splits=len(bags), topics=channels, stereo_pairs=len(pair),
        complete_stereo_native_feedback_stamps=len(pair.keys() & native.keys() & feedback.keys()),
        missing_left_partner=len(right.keys()-left.keys()), missing_right_partner=len(left.keys()-right.keys()),
        clock_to_pair=stats(clock_to_pair.values()), pair_to_native=delays(native,pair),
        native_to_feedback=delays(feedback,native), clock_to_feedback=delays(feedback,mapped),
        clock_to_native=delays(native,mapped), clock_to_stereo_publish_log=delays(traced,mapped),
        stereo_publish_log_to_pair_receipt=delays(pair,traced),
        admitted_initial_age_ms=stats(initial), control_feedback_source_age_ms=stats(controller_age),
        admission_starvation=admission_starvation(snapshots),
        stale_windows=len(stale), router_stale_episodes=stale,
        router_reasons=dict(Counter(r.get('reason','unreported') for r in snapshots)),
        stereo_pub_callback_ms=stats(callback_ms.values()), graphics=graphics,
        slowest_camera_stamps=[dict(source_ns=t, clock_to_pair_ms=clock_to_pair[t],
                                    pair_to_native_ms=(native[t]-pair[t])/MS if t in native else None,
                                    native_to_feedback_ms=(feedback[t]-native[t])/MS
                                    if t in feedback and t in native else None) for t in slowest],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--window', choices=WINDOWS, default='prefix')
    parser.add_argument('--seconds', type=float, help='optional source-duration cap')
    parser.add_argument('--label', help='experiment profile label')
    parser.add_argument('--out', type=Path, help='new JSON output path, defaults to stdout')
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('--seconds must be finite and positive')
    try:
        result = json.dumps(audit(args.run,args.window,args.seconds,args.label),indent=2,allow_nan=False)+'\n'
        if args.out:
            with args.out.open('x') as stream:
                stream.write(result)
        else:
            print(result,end='')
    except (OSError, ValueError, sqlite3.Error) as error:
        parser.exit(2, f'{error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
