"""Decompose B0 live feedback arrival delays without using simulator truth."""

import argparse
import json
from pathlib import Path
import re
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from audit_b0_live_rtabmap import (
    RAW_LEFT, RAW_RIGHT, cdr_source_tick, clock_window, fault_windows, rows,
    stamp_log, stat_ms, task_window,
)


NATIVE = '/stage2_vio/okvis_odometry'
QUALITY = '/stage2_vio/stage2_state_quality'
FEEDBACK = '/stage2/feedback/odometry'
SONAR = '/bluerov2/msis/last_beam'
TRACE = re.compile(
    r'\[(\d+)\.(\d{9})\].*STAGE1_STEREO snapshot=\d+ stamp_ns=(\d+) publish_us=(\d+)'
)
ASYNC_TOTAL = re.compile(r'STAGE1_STEREO_ASYNC_TOTAL submitted=(\d+) completed=(\d+) not_ready=(\d+)')
GRAPHICS = re.compile(
    r'STAGE1_GRAPHICS .*render_hz=([\d.]+) pipeline_mean_ms=([\d.]+) display_hud_mean_ms=([\d.]+) '
    r'query_mean_ms=([\d.]+) swap_mean_ms=([\d.]+) gpu_samples=(\d+) gpu_mean_ms=([\d.]+)')
RENDER_FIELDS = ('render_hz','pipeline_mean_ms','display_hud_mean_ms','query_mean_ms',
                 'swap_mean_ms','gpu_samples','gpu_mean_ms')


def delays(end, start):
    return stat_ms([(end[t] - start[t]) / 1e6 for t in end.keys() & start.keys()])


def camera_trace(lines):
    publish_done, callback_us = {}, {}
    for line in lines:
        match = TRACE.search(line)
        if match:
            sec, ns, sample, duration = map(int, match.groups())
            publish_done[sample] = sec * 10**9 + ns
            callback_us[sample] = duration
    return publish_done, callback_us


def graphics_trace(lines):
    windows, readbacks = [], []
    for line in lines:
        m = GRAPHICS.search(line)
        if m:
            windows.append(dict(zip(RENDER_FIELDS,map(float,m.groups()))))
        m = ASYNC_TOTAL.search(line)
        if m:
            readbacks.append(dict(zip(('submitted','completed','not_ready_polls'),map(int,m.groups()))))
    return dict(scope='all simulator windows including setup and tail; not per-frame sensor timings',
                graphics_windows=windows, stereo_async_camera_totals=readbacks)


def stale_episodes(snapshots, start, stop):
    episodes = []
    pending = None
    for row in snapshots:
        tick = row.get('source_clock_ns')
        if not isinstance(tick, int) or tick < start:
            continue
        if tick > stop:
            break
        stamp = row.get('source_ns')
        if row['reason'] == 'stale_source_stamp':
            if pending is None:
                pending = {'start_source_ns': tick, 'old_sample_ns': stamp,
                           'first_age_ms': (tick - stamp) / 1e6, 'stale_checks': 0}
                episodes.append(pending)
            pending['stale_checks'] += 1
        elif pending is not None and row.get('odometry_published'):
            pending['replaced_by_sample_ns'] = stamp
            pending['replacement_age_ms'] = (tick - stamp) / 1e6
            pending['stale_to_replacement_ms'] = (tick - pending['start_source_ns']) / 1e6
            pending = None
    return episodes


def audit(run):
    lo, hi, terminal, events = task_window(run)
    lines = (run/'run.log').read_text(errors='replace').splitlines()
    traced, publish_us = camera_trace(lines)
    traced = {t: w for t, w in traced.items() if lo <= t <= hi}
    (bag,) = (run / 'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri() + '?mode=ro', uri=True) as db:
        wall_duration, clock = clock_window(db, lo, hi)
        by_topic = {topic: stamp_log(db, topic, lo, hi)[0]
                    for topic in (RAW_LEFT, RAW_RIGHT, NATIVE, FEEDBACK, SONAR)}
        left, right, native, feedback, sonar = by_topic.values()
        pair = {t: max(left[t], right[t]) for t in left.keys() & right.keys()}
        quality = {}
        for _, buf in rows(db, QUALITY):
            q = json.loads(deserialize_message(buf, String).data)
            if lo <= q['source_ns'] <= hi and q['horizontal_valid'] is True:
                quality[q['source_ns']] = q['covariance_ms']
        source = {}
        last_tick = 0
        for wall, buf in rows(db, '/clock', header_only=True):
            t = cdr_source_tick(buf)
            if t > last_tick:
                source[t] = wall
                last_tick = t
        origin_src, origin_wall = next(iter(source.items()))
        stamps = sorted(pair.keys() | native.keys() | feedback.keys() | traced.keys())
        receipt = np.interp([t - origin_src for t in stamps], [t - origin_src for t in source],
                            [w - origin_wall for w in source.values()], left=np.nan, right=np.nan)
        mapped = {t: origin_wall + round(w) for t, w in zip(stamps, receipt) if np.isfinite(w)}

    with (run / 'feedback.jsonl').open() as f:
        snapshots = [r for line in f if (r := json.loads(line))['event']=='snapshot']
    faults = stale_episodes(snapshots,lo,hi)
    ages = [(r['source_clock_ns']-r['source_ns'])/1e6 for r in snapshots
            if r.get('full_state_valid') and isinstance(r.get('source_clock_ns'),int)
            and isinstance(r.get('source_ns'),int) and lo<=r['source_clock_ns']<=hi]
    pauses = fault_windows(events, lo, hi)
    return dict(
        run=run.name, terminal=terminal, clock=clock,
        stereo_pairs=len(pair), stereo_pair_source_hz=len(pair)/((hi-lo)/1e9),
        traced_stereo_pairs=len(traced),
        traced_native_same_stamp=len(traced.keys() & native.keys()),
        stereo_pair_source_gap_ms=stat_ms(np.diff(sorted(pair))/1e6),
        feedback_source_gap_ms=stat_ms(np.diff(sorted(feedback))/1e6),
        matched_native_and_valid_quality=len(pair.keys() & native.keys() & quality.keys()),
        matched_feedback=len(pair.keys() & feedback.keys()), sonar_beam_count=len(sonar),
        sonar_beam_source_hz=len(sonar) / ((hi - lo) / 1e9),
        pilot_pauses=len(pauses), pilot_pause_total_s=sum(b - a for a, b in pauses) / 1e9,
        router_stale_episodes=faults,
        timing_basis='Source ticks mapped via recorder /clock receipt; receipt delay is not a CPU or GPU timer.',
        clock_to_pair=delays(pair, mapped), clock_to_stereo_publish_log=delays(traced, mapped),
        clock_to_native=delays(native, mapped), clock_to_feedback=delays(feedback, mapped),
        pair_to_native=delays(native, pair), pair_to_feedback=delays(feedback, pair),
        stereo_publish_to_native=delays(native,traced),
        native_to_feedback=delays(feedback,native), admitted_pose_source_age_ms=stat_ms(ages),
        stereo_publish_callback_ms=stat_ms([publish_us[t] / 1000 for t in traced]),
        covariance_callback_ms=stat_ms(list(quality.values())), recorder_wall_duration_s=wall_duration,
        graphics=graphics_trace(lines),
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    args = ap.parse_args()
    print(json.dumps(audit(args.run.resolve()), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
