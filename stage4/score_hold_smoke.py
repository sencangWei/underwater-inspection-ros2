"""Score an isolated B0 scripted-joystick hold smoke, not BR/H acceptance."""

import argparse
import json
import math
from pathlib import Path


NS = 1_000_000_000
HOLD_SECONDS = 10
MAX_SAMPLE_GAP_NS = 250_000_000
FINAL_ERROR_LIMIT_M = .10
MODES = {'manual', 'brake', 'return', 'hold'}
EVENTS = {'hold_sample', 'task_finished', 'run_finished', 'run_failed', 'pose_gap_neutral', 'pose_gap_recovered'}


def stamp(row):
    t = row.get('source_ns')
    if type(t) is not int or t <= 0:
        raise ValueError('expected a positive integer source_ns')
    return t


def vector(row, field, size):
    values = row[field]
    if (not isinstance(values, (tuple, list)) or len(values) != size
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in values)):
        raise ValueError(f'expected {size} finite values in {field}')
    return tuple(values)


def read_rows(path, feedback_source):
    with path.open() as stream:
        for n,line in enumerate(stream,1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if row.get('event') not in EVENTS:
                    continue
                if row.get('feedback_source') != feedback_source:
                    raise ValueError(f'only explicit {feedback_source} feedback may be scored')
                stamp(row)
                if row['event'] == 'hold_sample':
                    if row.get('mode') not in MODES:
                        raise ValueError('unrecognized hold mode')
                    vector(row,'ne_m',2)
                    vector(row,'velocity_ne_mps',2)
                    vector(row,'wrench_frd',4)
                    if row.get('lock_ne_m') is not None:
                        vector(row,'lock_ne_m',2)
                if row['event'] == 'pose_gap_neutral':
                    fx,fy,_,yaw=vector(row,'wrench_frd',4)
                    if feedback_source!='svin2' or any((fx,fy,yaw)):
                        raise ValueError('only estimated neutral pauses without horizontal or yaw wrench may be scored')
                yield row
            except (AttributeError, KeyError, ValueError, TypeError) as error:
                raise ValueError(f'{path}:{n}: {error}') from error


def first(rows, mode, after, before):
    return next((r for r in rows if r['mode'] == mode and after < stamp(r) <= before),None)


def hold_window(samples, initial, lock, task_end):
    trial = []
    after_initial = False
    for row in samples:
        if row is initial:
            after_initial = True
        if not after_initial:
            continue
        if (stamp(row)>task_end or row['mode']!='hold' or row.get('translation_permitted') is not True
                or row.get('lock_ne_m')!=lock
                or row.get('lock_stamp_ns')!=initial.get('lock_stamp_ns')):
            break
        if trial and stamp(row)-stamp(trial[-1])>MAX_SAMPLE_GAP_NS:
            break
        trial.append(row)
    if not trial:
        return 0.,None,None,None
    cutoff=stamp(trial[0])+HOLD_SECONDS*NS
    elapsed=(stamp(trial[-1])-stamp(trial[0]))/NS
    end_index=next((i for i,r in enumerate(trial) if stamp(r)>=cutoff),None)
    achieved=trial if end_index is None else trial[:end_index]
    final=tuple(achieved[-1]['ne_m'])
    if end_index is not None:
        a,b=trial[end_index-1:end_index+1]
        fraction=(cutoff-stamp(a))/(stamp(b)-stamp(a))
        final=tuple(u+fraction*(v-u) for u,v in zip(a['ne_m'],b['ne_m']))
    max_error=max(math.dist(final,lock),*(math.dist(r['ne_m'],lock) for r in achieved))
    return elapsed,max_error,math.dist(final,lock),final


def score(source_dir, feedback_source='truth'):
    if feedback_source not in ('truth','svin2'):
        raise ValueError('unsupported feedback source')
    rows=list(read_rows(Path(source_dir)/'pilot.jsonl', feedback_source))
    samples=[r for r in rows if r['event']=='hold_sample']
    if any(stamp(a)>=stamp(b) for a,b in zip(samples,samples[1:])):
        raise ValueError('hold_sample source stamps must be strictly increasing')
    releases=[r for r in samples if r.get('reason')=='locked_on_release']
    release=releases[0] if releases else None
    early_brake=next((r for r in samples
                      if release and r['mode']=='brake' and r.get('reason')=='awaiting_release_pose'
                      and r.get('joy_stamp_ns')==release.get('lock_stamp_ns')
                      and stamp(r)<stamp(release)),None)
    finish=next((r for r in rows if r['event']=='task_finished'),None)
    run_finish=next((r for r in rows if r['event']=='run_finished'),None)
    failed=any(r['event']=='run_failed' for r in rows)
    lock=release.get('lock_ne_m') if release else None
    lock_time=release.get('lock_stamp_ns') if release else None
    latch_ok=bool(len(releases)==1 and release['mode']=='brake'
                  and release.get('reset_integrators') is True and lock is not None
                  and type(lock_time) is int and 0<lock_time<=stamp(release))
    termination_ok=bool(finish and run_finish and stamp(finish)<=stamp(run_finish) and not failed
                        and finish.get('task_reference_completed') is True
                        and run_finish.get('task_reference_completed') is True)
    end=stamp(finish) if finish else (stamp(samples[-1]) if samples else 0)
    returning=first(samples,'return',stamp(release),end) if release else None
    holding=first(samples,'hold',stamp(returning),end) if returning else None
    phases=([r for r in samples if stamp(release)<=stamp(r)<=stamp(holding)]
            if release and holding else [])
    rank={'brake':0,'return':1,'hold':2}
    ranks=[rank.get(r['mode'],-1) for r in phases]
    ordered=bool(phases and ranks==sorted(ranks) and min(ranks)==0 and max(ranks)==2
                 and all(stamp(b)-stamp(a)<=MAX_SAMPLE_GAP_NS for a,b in zip(phases,phases[1:])))
    lock_preserved=bool(latch_ok and phases and all(
        r.get('lock_ne_m')==lock and r.get('lock_stamp_ns')==lock_time for r in phases))
    neutral=[stamp(r) for r in rows if r['event']=='pose_gap_neutral']
    recovery=[r for r in rows if r['event']=='pose_gap_recovered']
    # A neutral interruption is not a hold sample or slow feedback. End the
    # first uninterrupted lock window even if the next pose arrives in 20 ms.
    end_of_hold=min([end]+[t-1 for t in neutral if holding and t>=stamp(holding)])
    duration,max_error,final_error,final_ne=(hold_window(samples,holding,lock,end_of_hold)
                                            if holding and lock else (0.,None,None,None))
    checks=dict(single_aligned_release_and_reset=latch_ok,task_and_run_finished=termination_ok,
                ordered_brake_return_hold=ordered,lock_preserved_through_transition=lock_preserved,
                continuous_hold_at_least_10_s=duration>=HOLD_SECONDS,
                final_10_s_horizontal_error_below_0p10_m=bool(duration>=HOLD_SECONDS
                    and final_error is not None and final_error<FINAL_ERROR_LIMIT_M))
    result = dict(
        case='B0',feedback_source=feedback_source,
        metric_frame='controller feedback, not independent physical evaluation',
        scope='scripted simulated joystick functional smoke only, not manual BR/H acceptance',
        passed=all(checks.values()),checks=checks,control_samples=len(samples),release_events=len(releases),
        lock_ne_m=lock,lock_source_ns=lock_time,
        first_brake_source_ns=stamp(early_brake or release) if release else None,
        lock_latch_source_ns=stamp(release) if release else None,
        first_return_source_ns=stamp(returning) if returning else None,
        first_hold_source_ns=stamp(holding) if holding else None,
        latch_record_offset_s=(stamp(release)-lock_time)/NS if latch_ok else None,
        feedback_horizontal_speed_at_latch_mps=math.hypot(*release['velocity_ne_mps']) if release else None,
        release_wrench_command_frd=release['wrench_frd'] if release else None,
        horizontal_speed_at_first_return_mps=math.hypot(*returning['velocity_ne_mps']) if returning else None,
        brake_to_first_return_s=(stamp(returning)-stamp(early_brake or release))/NS if returning else None,
        overshoot_at_first_return_m=math.dist(returning['ne_m'],lock) if returning and lock else None,
        release_to_hold_s=(stamp(holding)-lock_time)/NS if holding and latch_ok else None,
        continuous_hold_s=duration,hold_window_s=HOLD_SECONDS,maximum_allowed_sample_gap_s=MAX_SAMPLE_GAP_NS/NS,
        max_hold_horizontal_error_m=max_error,final_hold_horizontal_error_m=final_error,final_hold_ne_m=final_ne,
        horizontal_error_window_definition='through first 10 hold seconds (interpolated endpoint) or available partial interval')
    if neutral or recovery:
        result.update(pose_gap_neutral_cycles=len(neutral),pose_gap_recoveries=len(recovery),
                      pose_gap_neutral_source_ns=neutral)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source_dir',type=Path)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--feedback-source',choices=('truth','svin2'),default='truth')
    args=parser.parse_args()
    data=score(args.source_dir, feedback_source=args.feedback_source)
    summary=json.dumps(data,indent=2,allow_nan=False)+'\n'
    if args.out:
        with args.out.open('x') as stream:
            stream.write(summary)
    else:
        print(summary,end='')
    return 0 if data['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
