"""Summarize physics-only truth station-keeping response under a scripted current.

Metrics follow the ROV response report's emphasis on peak excursion, heading,
settling/recovery, command activity and saturation. It is a diagnostic, not
formal H3/SVIn2 acceptance.
"""

import argparse
import json
import math
from pathlib import Path


NS = 1_000_000_000
MAX_FORCE_N = 55.0


def wrap(angle):
    return (angle + math.pi) % (2. * math.pi) - math.pi


def score_run(run):
    rows = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines() if line.strip()]
    lane = run/'config_snapshot/render_lane.json'
    profile = json.loads(lane.read_text()) if lane.is_file() else {}
    applied = next((r for r in rows if r.get('event') == 'disturbance_observed'), None)
    failed = next((r.get('reason') for r in rows if r.get('event') == 'run_failed'), None)
    finished = any(r.get('event') == 'task_finished' for r in rows)
    if applied is None:
        return dict(run=run.name, failure=failed, applied=False, finished=finished)
    samples = [r for r in rows if r.get('event') == 'hold_sample' and r['source_ns'] >= applied['source_ns']]
    if not samples:
        return dict(run=run.name, failure=failed, applied=True, finished=finished, samples=0)
    t0 = applied['source_ns']
    lock = samples[0]['lock_ne_m']
    yaw0 = samples[0]['lock_yaw_rad']
    drift, heading, speed, times, modes = [], [], [], [], []
    last_force = None
    tv = 0.
    saturated = 0
    peak_force = 0.
    for r in samples:
        drift.append(math.dist(r['ne_m'], lock))
        heading.append(abs(math.degrees(wrap(r['yaw_rad'] - yaw0))))
        speed.append(math.hypot(*r['velocity_ne_mps']))
        times.append((r['source_ns'] - t0) / NS)
        modes.append(r['mode'])
        f = r['wrench_frd']
        peak_force = max(peak_force, abs(f[0]), abs(f[1]))
        if abs(f[0]) >= MAX_FORCE_N - 0.05 or abs(f[1]) >= MAX_FORCE_N - 0.05:
            saturated += 1
        if last_force is not None:
            tv += sum(abs(a - b) for a, b in zip(f[:2], last_force[:2]))
        last_force = f
    peak_i = max(range(len(drift)), key=lambda i: drift[i])
    within_010 = next((times[i] for i, d in enumerate(drift) if i > 0 and d <= .10 and
                       max(drift[i:]) <= .10), None)
    transitions = []
    prev = None
    for t, mode in zip(times, modes):
        if mode != prev:
            transitions.append(dict(t=round(t, 3), mode=mode))
            prev = mode
    duration = times[-1]
    return dict(
        run=run.name,
        current_target_ned_mps=profile.get('current_target_ned_mps'),
        controller_overrides=profile.get('controller_overrides'),
        applied=True,
        finished=finished,
        failure=failed,
        duration_s=round(duration, 3),
        peak_drift_m=round(drift[peak_i], 4),
        peak_time_s=round(times[peak_i], 3),
        final_drift_m=round(drift[-1], 4),
        rmse_drift_m=round(math.sqrt(sum(d*d for d in drift) / len(drift)), 4),
        max_heading_deg=round(max(heading), 3),
        mean_speed_mps=round(sum(speed) / len(speed), 4),
        max_speed_mps=round(max(speed), 4),
        mode_transitions=transitions,
        peak_axis_force_n=round(peak_force, 2),
        force_saturation_fraction=round(saturated / len(samples), 4),
        command_tv_fx_fy=round(tv, 2),
        time_back_within_0p10m_s=round(within_010, 3) if within_010 is not None else None,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    results = [score_run(run) for run in args.runs]
    text = json.dumps(results, indent=2, allow_nan=False) + '\n'
    if args.out:
        args.out.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
