"""Measure Stage 4 BR/H diagnostic motion from a sealed truth-feedback run."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from bisect import bisect_left, bisect_right
import json
from math import hypot, isfinite
from pathlib import Path
import sqlite3
from statistics import mean

from audit_hold_smoke_truth import (JOY_TOPIC, MAX_TRUTH_GAP_NS, NS, TRUTH, bag_streams,
                                  index_samples, interpolate, physical_metrics, read_jsonl, valid_stamp)


TRIALS = {'BR2': ('B0', .3), 'BR3': ('B0', .5), 'BR4': ('B0', .8),
          'H1': ('B0', .5), 'H2': ('B0', .5), 'H3': ('B1', .5)}
STEADY_NS = 2 * NS
SPEED_TOLERANCE = .03
JOY_GAP_NS = 250_000_000  # The isolated hold controller's input freshness boundary.
DEADZONE = .08


def window_stamps(times, start, end):
    return [start, *times[bisect_right(times, start):bisect_left(times, end)], end]


def max_gap(stamps):
    return max((b-a for a,b in zip(stamps, stamps[1:])), default=0)


def steady_window(release, task_start, nominal, truth, times, joy):
    start = release - STEADY_NS
    bag_covers = bool(times and times[0] <= start and release <= times[-1])
    stamps = window_stamps(times, start, release)
    gap = max_gap(stamps)
    cadence_ok = bag_covers and gap <= MAX_TRUTH_GAP_NS
    joy_times = sorted(joy)
    last_at_start = bisect_right(joy_times, start) - 1
    pressed = [] if last_at_start < 0 else joy_times[last_at_start:bisect_left(joy_times, release)]
    forward_joy = bool(pressed and max_gap([*pressed, release]) <= JOY_GAP_NS
                       and all(joy[t][0] > DEADZONE and all(abs(a) <= DEADZONE for a in joy[t][1:])
                               for t in pressed))
    begin_after_task = valid_stamp(task_start) and task_start <= start
    result = dict(start_source_ns=start, end_source_ns=release, required_duration_s=STEADY_NS/NS,
                  inside_task=begin_after_task, truth_cadence_ok=cadence_ok,
                  max_truth_gap_ms=gap/1e6, truth_gap_limit_ms=MAX_TRUTH_GAP_NS/1e6,
                  recorded_truth_samples=bisect_right(times, release)-bisect_left(times, start),
                  continuously_forward_joy=forward_joy, covered_and_in_nominal_band=False,
                  reason=None, speed_min_mps=None, speed_mean_mps=None, speed_max_mps=None)
    if not (cadence_ok and begin_after_task):
        result['reason'] = 'short_task_prefix_or_truth_coverage_gap'
        return result
    try:
        speeds = [hypot(*interpolate(t, times, truth)[1][:2]) for t in stamps]
    except ValueError:
        result.update(truth_cadence_ok=False, reason='missing_close_truth_endpoint_bracket')
        return result
    tolerance = nominal * SPEED_TOLERANCE
    all_in_band = all(abs(v - nominal) <= tolerance + 1e-12 for v in speeds)
    result.update(speed_min_mps=min(speeds), speed_mean_mps=mean(speeds), speed_max_mps=max(speeds),
                  covered_and_in_nominal_band=forward_joy and all_in_band,
                  reason=('invalid_or_nonforward_joy' if not forward_joy else
                          'truth_speed_outside_diagnostic_band' if not all_in_band else None))
    return result


def trial_motion(pilot, truth_rows, joy_rows, nominal):
    samples = [r for r in pilot if r.get('event') == 'hold_sample']
    stamps = [r.get('source_ns') for r in samples]
    if any(r.get('feedback_source') != 'truth' for r in pilot):
        raise ValueError('only explicit truth feedback may be audited here')
    if not (all(valid_stamp(t) for t in stamps) and all(b > a for a,b in zip(stamps, stamps[1:]))):
        raise ValueError('control samples are missing positive and strictly increasing source stamps')
    truth, joy = index_samples(truth_rows), index_samples(joy_rows)
    physical = physical_metrics(samples, truth_rows, joy_rows)
    failures = [r.get('reason', 'not_logged') for r in pilot if r.get('event') == 'run_failed']
    result = dict(physical_truth=physical, run_failures=failures,
                  nominal_release_speed_mps=nominal, release_speed_tolerance_fraction=SPEED_TOLERANCE,
                  release_speed_in_band=None, release_speed_error_percent=None,
                  steady_window_diagnostic=None, timing_s=None, first_return_reference=None,
                  lock_reset_logged=False, complete_truth_hold_window=False)
    if not physical['available']:
        return result
    times = sorted(truth)
    release, brake = physical['joy_release_source_ns'], physical['brake_source_ns']
    returned, held = physical['return_source_ns'], physical['hold_source_ns']
    tasks = [r.get('source_ns') for r in pilot if r.get('event') == 'task_started']
    lock = next(r for r in samples if r.get('reason') == 'locked_on_release')
    if not release <= brake <= physical['lock_latch_source_ns'] or (returned is not None and returned <= lock['source_ns']):
        raise ValueError('inconsistent source clock for release, braking, latch or return')
    speed = physical['actual_horizontal_speed_at_release_mps']
    speed_error = (speed-nominal)/nominal
    result.update(release_speed_in_band=abs(speed_error) <= SPEED_TOLERANCE+1e-12,
                  release_speed_error_percent=speed_error*100,
                  lock_reset_logged=lock.get('reset_integrators') is True,
                  steady_window_diagnostic=steady_window(release, tasks[0] if len(tasks)==1 else None,
                                                         nominal, truth, times, joy),
                  complete_truth_hold_window=physical['complete_hold_window'],
                  timing_s=dict(release_to_brake_command=(brake-release)/NS,
                                release_to_return=(returned-release)/NS if returned else None,
                                brake_command_to_return=(returned-brake)/NS if returned else None,
                                return_to_first_hold=(held-returned)/NS if held and returned else None))
    if returned is not None:
        p0, v0 = interpolate(release, times, truth)
        p, v = interpolate(returned, times, truth)
        d = p[:2]-p0[:2]
        u = v0[:2]/speed if speed else None
        result['first_return_reference'] = dict(source_ns=returned, world_ne_m=p[:2].tolist(),
                                                speed_mps=hypot(*v[:2]),
                                                displacement_world_ne_m=d.tolist(),
                                                displacement_along_release_direction_m=float(d @ u) if speed else None,
                                                scope='truth at first return command, not claimed zero velocity')
    return result


def audit(run, trial):
    case, speed = TRIALS[trial]
    summary = json.loads((run/'summary.json').read_text())
    if (summary.get('feedback_source') != 'truth' or summary.get('case') != case
            or summary.get('capture_complete') is not True):
        raise ValueError(f'{trial} needs a sealed {case} run with explicit truth feedback')
    data = bag_streams(run/'raw')
    pilot = read_jsonl(run/'pilot.jsonl')
    physics = run/'config_snapshot/hold_physics.json'
    origin = (json.loads(physics.read_text()).get('joy_source') if physics.is_file() else
              summary.get('joystick_source'))
    return dict(run=str(run), requested_trial=trial, case=case, feedback_source='truth',
                truth_use='control logic comparison and independent source-stamp motion measurements',
                scope='individual diagnostic only, not formal BR/H acceptance',
                eligible_for_formal_count=False,
                reported_joystick_origin=origin or 'unverified',
                task_completed_in_capture=summary.get('completed') is True,
                prediction_status='not evaluated, requires a frozen closed-loop model from independent runs',
                **trial_motion(pilot, data[TRUTH], data[JOY_TOPIC], speed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--trial', required=True, choices=TRIALS)
    parser.add_argument('--out', type=Path, help='write a new JSON artifact instead of stdout')
    args = parser.parse_args()
    try:
        report = audit(args.run, args.trial)
        exit_code = 0
    except (AttributeError, KeyError, OSError, TypeError, ValueError, sqlite3.Error) as error:
        report = dict(run=str(args.run), requested_trial=args.trial, error=str(error),
                      eligible_for_formal_count=False)
        exit_code = 2
    payload = json.dumps(report, indent=2, allow_nan=False)+'\n'
    if args.out:
        with args.out.open('x') as stream:
            stream.write(payload)
    else:
        print(payload, end='')
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
