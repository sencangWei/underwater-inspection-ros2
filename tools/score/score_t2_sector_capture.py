import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import sys as _sys
from pathlib import Path as _Path
_sys.path.insert(0, str(_Path(__file__).resolve().parents[1] / "experiments" / "audits"))
_sys.path.insert(0, str(_Path(__file__).resolve().parents[1] / "experiments" / "probes"))
"""Score prerecorded paired sector measurements, never feed fixture truth to the fitter."""

import argparse
from bisect import bisect_right
from collections import Counter
import csv
from functools import partial
import json
import math
from pathlib import Path
import sqlite3
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from audit_t2_lateral_capture import (
    TARGETS, RANGE_TOLERANCE_M, cylinder_ray, relative_body_xy, scene_targets,
)
from run_t2_sector_capture import TOPIC
from t2_planar_sonar_map import NS, ROOT, read_topic, source_ns
from t2_sector_warm_start import damping_retry, retry, transported_seed
from t2_velocity_modes import profile_solver, axis
from t2_short_range_beam import short_rows
from t2_acoustic_readiness import acoustic_readiness


# The prior envelope used hypot(.30, .18), which only bounds orthogonal motion.
# Use the sum of the existing T2 current and command design values for this
# fixture-only search proof. This is not a tracking-validity or safety gate.
T2_FIXTURE_SEARCH_SPEED_MPS = .30 + .18


def biggest_gap(ticks, first, last):
    return max(np.diff([first, *sorted(set(t for t in ticks if first < t < last)), last]))/NS


def sector_phases(beams, initial, changes):
    """Wait for the first physically measured new starting bearing per epoch."""
    if not changes:
        return [(tuple(initial), beams)]
    starts = []
    for i, change in enumerate(changes):
        low, high = change['sector']
        old_low = initial[0] if i == 0 else changes[i-1]['sector'][0]
        if low >= old_low:
            raise ValueError('fixture validation requires each new low edge outside the previous sector')
        next_switch = changes[i+1]['requested_source_ns'] if i+1 < len(changes) else float('inf')
        # The sensor capture tick can be one physics step behind the latest
        # /clock already observed by the command client. Only a bearing never
        # present in the previous sector identifies the start.
        requested = change['requested_source_ns']
        # Stonefish converts both stamps from floating seconds. At long
        # epochs a single 10 ms tick can differ by one float ULP after
        # nanosecond conversion. Do not skip the measured edge for that.
        precision_ns = math.ceil(math.ulp(requested / NS) * NS)
        earliest = requested - 10_000_000 - precision_ns
        start = next((b['stamp_ns'] for b in beams
                      if earliest <= b['stamp_ns'] < next_switch
                      and b['bearing_bin'] == low), None)
        if start is None:
            raise ValueError('a new service setting did not produce its measured starting bearing')
        starts.append(start)
    cut = [min(t, c['requested_source_ns']) for t,c in zip(starts,changes)]
    phases = [(tuple(initial), [b for b in beams if b['stamp_ns'] < cut[0]])]
    for i, (start,change) in enumerate(zip(starts,changes)):
        low, high = change['sector']
        stop = cut[i+1] if i+1 < len(cut) else float('inf')
        rows = [b for b in beams if start <= b['stamp_ns'] < stop]
        if any(not low <= b['bearing_bin'] <= high for b in rows):
            raise ValueError('opted-in sector appears not to match captured samples')
        phases.append(((low,high), rows))
    return phases


def replay_phase(scans, imu, pressure, clocks, bounds, start, end, lever, mount, stream, warm=None,
                 beam_parser=None, *, task_only_support=False):
    """Source-causal benchmark of the existing fitter on one mechanical epoch."""
    Inputs, evaluate, old = stream
    trace = []
    inp = Inputs(lambda event,**data:trace.append(dict(event=event,**data)), sector=bounds,
                 beam_parser=beam_parser)
    streams = [(source_ns(m.header.stamp),old.SONAR,m) for m in scans]
    streams.extend((source_ns(m.header.stamp),old.IMU,m) for m in imu)
    streams.extend((source_ns(m.header.stamp),old.PRESSURE,m) for m in pressure)
    streams.sort(key=lambda x:x[0])
    i = 0
    fits = []
    imu_ticks = [source_ns(m.header.stamp) for m in imu] if warm is not None else []
    for clock in clocks:
        inp.add_clock(clock)
        while i < len(streams) and streams[i][0] <= clock:
            _,topic,msg = streams[i]
            if topic == old.SONAR:
                inp.add_sonar(msg)
            else:
                inp.add_motion(topic,msg)
            i += 1
        while (job := inp.next_job()) is not None:
            options = {}
            if warm is not None:
                options['warm_start'] = (warm.get('last'), clock, imu[:bisect_right(imu_ticks, clock)])
            estimate = evaluate(job,lever,mount,sector=bounds,fast_surfels=True,**options)
            in_task = start <= estimate['reference_ns'] < estimate['moving_ns'] <= end
            if estimate['status'] == 'accepted' and (in_task or not task_only_support):
                inp.last_emitted_support_ns = estimate['support_last_ns']
            if not in_task:
                if estimate['status'] == 'accepted' and task_only_support:
                    trace.append(dict(event='not_emitted', reason='outside_task_anchor_window',
                                      reference_ns=estimate['reference_ns'], moving_ns=estimate['moving_ns'],
                                      decision_clock_ns=clock))
                continue
            estimate['decision_clock_ns'] = clock
            fits.append(estimate)
            if warm is not None and estimate['status'] == 'accepted':
                warm['last'] = estimate
    return trace, fits


def score_capture(capture, out, *, fixture_speed_envelope=False, causal_warm_start=False,
                  oscillation_retry=False, audit_velocity_modes=False, task_only_support=False):
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import FluidPressure, Imu, LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    from acoustic_xy_guard import FRESH_NS
    from ping360_stream import Inputs, evaluate, fit, old

    frozen_policy = fit.POLICY
    policy = dict(frozen_policy)
    if fixture_speed_envelope:
        policy['maximum_horizontal_speed_mps'] = T2_FIXTURE_SEARCH_SPEED_MPS

    def evaluate_pair(job, *args, warm_start=None, **kwargs):
        # Serial, isolated, offline benchmark. Do not alter the live front end
        # or overwrite the phase 2 hash-pinned policy on disk.
        previous = fit.POLICY
        fit.POLICY = policy
        try:
            solver = fit.fit
            if warm_start is not None:
                previous_motion, clock, imu_prefix = warm_start
                seed, why = transported_seed(previous_motion, job[2]['reference_ns'], clock,
                                             imu_prefix, old.transport, FRESH_NS)
                solver = partial(retry, fit, seed, why)
            if oscillation_retry:
                def damped(data, dt, yaw, **options):
                    return damping_retry(fit, solver(data, dt, yaw, **options), data, dt, yaw, **options)
                kwargs['velocity_fitter'] = damped
            elif warm_start is not None:
                kwargs['velocity_fitter'] = solver
            if audit_velocity_modes:
                kwargs['velocity_fitter'] = partial(profile_solver, fit, kwargs.get('velocity_fitter', solver))
            return evaluate(job, *args, **kwargs)
        finally:
            fit.POLICY = previous

    settings = json.loads((capture/'acquisition.json').read_text())
    start = settings['first_observed_clock_ns']+round(settings['task_offset_s']*NS)
    end = start+round(settings['task_duration_s']*NS)
    sectors = settings['sectors']
    bag, = (capture/'raw').glob('*.db3')
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        imu = read_topic(db, TOPIC+'/imu', Imu)
        pressure = read_topic(db, TOPIC+'/pressure', FluidPressure)
        clocks = [source_ns(m.clock) for m in read_topic(db, '/clock', Clock)]
        messages = {key: read_topic(db, TOPIC+f'/{key}/last_beam', LaserScan) for key in sectors}
        truth = read_topic(db, TOPIC+'/odometry', Odometry)
    if not clocks or clocks[-1] < end:
        raise ValueError('recording does not reach the prescribed task end')
    if not imu or not pressure or not truth or any(m.header.frame_id != 'world_ned' for m in truth):
        raise ValueError('missing measured IMU/pressure or simulator fixture evaluation pose')
    tf = {source_ns(m.header.stamp): m.pose.pose for m in truth if source_ns(m.header.stamp) > 0}
    ticks = np.array(sorted(tf), dtype=np.int64)
    xyz = np.array([(tf[t].position.x, tf[t].position.y, tf[t].position.z) for t in ticks])
    angles = Rotation.from_quat([(tf[t].orientation.x, tf[t].orientation.y,
                                  tf[t].orientation.z, tf[t].orientation.w) for t in ticks])
    yaw = angles.as_euler('xyz')[:,2]
    epoch = int(ticks[0])
    interpolate = Slerp((ticks-epoch)/NS, angles)
    targets = scene_targets(ET.parse(capture/'config_snapshot/world.scn'))
    lever, mount = old.mount(capture)
    out.mkdir(parents=True)
    results = {}
    for key, bounds in sectors.items():
        scans = messages[key]
        if not scans or any(m.header.frame_id != f't2_sector_fixture/msis_{key}' for m in scans):
            raise ValueError(f'missing or wrong observed sensor frame: {key}')
        # The fixture carries an identical sonar mount; the vetted parser
        # expects the production frame name. No bearing, tick or data changes.
        for m in scans:
            m.header.frame_id = 'bluerov2/msis'
        short = settings.get('fixture_short_range_experiment',{}).get('arm') == key
        beam_parser = partial(short_rows, old) if short else old.native_rows
        beams = beam_parser(scans)
        phases = sector_phases(beams,bounds,settings.get('staged_sector_changes',[]) if key == 'staged' else [])
        sweeps = [(dict(meta, sector_native_bins=mechanical),rows)
                  for mechanical, phase in phases
                  for meta,rows in old.select_traversals(phase,*mechanical)[0]]
        hits = {}
        tables = []
        for beam in beams:
            t = beam['stamp_ns']
            j = int(np.searchsorted(ticks, t))
            if not start <= t <= end or j == 0 or j == len(ticks) or ticks[j]-ticks[j-1] > 30_000_000:
                continue
            w = (t-ticks[j-1])/(ticks[j]-ticks[j-1])
            rotation = interpolate((t-epoch)/NS)
            origin = ((1-w)*xyz[j-1]+w*xyz[j])+rotation.apply(lever)
            a = beam['angle_rad']
            ray = rotation.apply(mount @ np.array([np.cos(a), np.sin(a), 0.]))
            candidates = [(d,name) for name, geom in targets.items()
                          if (d := cylinder_ray(origin,ray,*geom)) is not None]
            distance, name = min(candidates, default=(None,None))
            r = beam['range_m']
            confirmed = (name if distance is not None and r is not None
                          and abs(distance-r) <= RANGE_TOLERANCE_M else None)
            if confirmed:
                hits[t] = (confirmed,beam['bearing_bin'])
            tables.append(dict(source_ns=t, task_s=(t-start)/NS, bearing_bin=beam['bearing_bin'],
                               candidate_range_m=r, predicted_target=name, expected_range_m=distance,
                               confirmed_target=confirmed))
        with (out/f'{key}-beam-geometry.csv').open('x',newline='') as f:
            writer = csv.DictWriter(f, fieldnames=tuple(tables[0]))
            writer.writeheader()
            writer.writerows(tables)
        task_sweeps = []
        both = []
        for meta, rows in sweeps:
            if not start <= meta['start_ns'] < meta['end_ns'] <= end:
                continue
            support = {name:len({hits[r['stamp_ns']][1] for r in rows
                                 if r['stamp_ns'] in hits and hits[r['stamp_ns']][0] == name})
                       for name in TARGETS}
            supported = all(n >= 3 for n in support.values())
            if supported and meta['status'] == 'native_ready':
                both.append(meta['end_ns'])
            task_sweeps.append(dict(**meta, confirmed_bins=support, both_structures=supported))

        # Process only source-available packets. This benchmark does not
        # simulate DDS delivery or deadline misses. Do not build a pair across
        # a service update because the physical sampling pattern changed.
        trace = []
        fits = []
        warm = {} if causal_warm_start else None
        by_tick = {source_ns(m.header.stamp):m for m in scans}
        for mechanical, phase in phases:
            if not phase:
                continue
            messages_in_phase = [by_tick[row['stamp_ns']] for row in phase]
            events, estimates = replay_phase(messages_in_phase,imu,pressure,clocks,mechanical,
                                             start,end,lever,mount,(Inputs,evaluate_pair,old),warm,beam_parser,
                                             task_only_support=task_only_support)
            trace.extend(dict(row,sector_native_bins=mechanical) for row in events)
            fits.extend(dict(row,sector_native_bins=mechanical) for row in estimates)
        accepted = [f for f in fits if f['status'] == 'accepted']
        in_task = [f for f in accepted if f['decision_clock_ns'] <= end]
        errors = []
        motions = []
        for row in fits:
            modes = row.get('velocity_mode_audit')
            if modes and ticks[0] <= row['reference_ns'] <= ticks[-1]:
                task_yaw = np.interp(row['reference_ns'], ticks, np.unwrap(yaw))
                c, s = np.cos(task_yaw), np.sin(task_yaw)
                frame = np.array([[c, -s], [s, c]])
                for mode in modes:
                    if mode['weak_body_fr'] is not None:
                        mode['weak_ned_ne_offline'] = axis(frame@mode['weak_body_fr']).tolist()
            expected = relative_body_xy(ticks, xyz[:,:2], yaw, row['reference_ns'],
                                        row['moving_ns'], 30_000_000)
            if expected is not None:
                separation = (row['moving_ns']-row['reference_ns'])/NS
                speed = float(np.linalg.norm(expected))/separation
                answer = row.get('T_reference_moving')
                if answer is not None and row['status'] == 'accepted':
                    errors.append(float(np.linalg.norm(expected - [answer['x_m'],answer['y_m']])))
                motions.append(dict(reference_s=(row['reference_ns']-start)/NS,
                                    moving_s=(row['moving_ns']-start)/NS,
                                    truth_midpoint_speed_mps=speed, truth_used_by_fitter=False,
                                    above_search_speed=speed>policy['maximum_horizontal_speed_mps'],
                                    accepted=row['status']=='accepted', reason=row.get('reason')))
        if motions:
            with (out/f'{key}-motion-audit.csv').open('x',newline='') as f:
                writer = csv.DictWriter(f, fieldnames=tuple(motions[0]))
                writer.writeheader()
                writer.writerows(motions)
        with (out/f'{key}-registrations.jsonl').open('x') as f:
            for row in (*trace,*fits):
                f.write(json.dumps(row,allow_nan=False)+'\n')
        results[key] = dict(
            sector_native_bins=bounds, sampled_sector_epochs=[b for b,_ in phases], total_native_beams=len(beams),
            observed_hz=(len(beams)-1)*NS/(beams[-1]['stamp_ns']-beams[0]['stamp_ns']),
            task_beams=len(tables), confirmed_beams=Counter(name for name,_ in hits.values()),
            task_sweeps=task_sweeps, two_structure_sweeps=len(both),
            last_two_structure_s=(both[-1]-start)/NS if both else None,
            longest_two_structure_gap_s=biggest_gap(both,start,end),
            registration_accepted=len(accepted),
            warm_start_results=Counter(row['warm_start_status'] for row in fits if 'warm_start_status' in row),
            damping_results=Counter(row['damping_status'] for row in fits if 'damping_status' in row),
            registration_accepted_available_during_task=len(in_task),
            observer_acoustic_readiness=acoustic_readiness(fits,start,end),
            latest_in_task_anchor_s=(in_task[-1]['moving_ns']-start)/NS if in_task else None,
            latest_in_task_available_s=(in_task[-1]['decision_clock_ns']-start)/NS if in_task else None,
            longest_gap_since_available_factor_s=biggest_gap(
                [f['decision_clock_ns'] for f in in_task],start,end),
            end_gap_since_available_factor_s=(end-(in_task[-1]['decision_clock_ns'] if in_task else start))/NS,
            registration_rejections=Counter(
                [row.get('reason') for row in trace if row.get('event')=='rejected']
                +[row.get('reason') for row in fits if row.get('status')=='rejected']),
            covered_fit_end_task_s=(accepted[-1]['moving_ns']-start)/NS if accepted else None,
            longest_accepted_anchor_gap_s=biggest_gap([f['moving_ns'] for f in accepted],start,end),
            registration_error_m=errors,
        )
    audit = dict(task_start_ns=start,task_end_ns=end,fixture_body_poses=len(ticks),
                 camera_or_control_launched=bool(settings.get('native_720p')),
                 flight_control_launched=False,truth_used_in_estimator=False,
                 registration='existing fitter and gates, source-gated, no live queue or truth',
                 acceptance_timing='moving anchors can precede task end even when support/decision is later; '
                                   'availability metrics exclude those packets',
                 speed_search_envelope_mps=policy['maximum_horizontal_speed_mps'],
                 causal_warm_start_enabled=causal_warm_start,
                 oscillation_retry_enabled=oscillation_retry,
                 task_only_support=task_only_support,
                 velocity_modes_audited=audit_velocity_modes,
                 fixture_short_range_experiment=settings.get('fixture_short_range_experiment'),
                 frozen_speed_search_envelope_mps=frozen_policy['maximum_horizontal_speed_mps'],
                 warp_window_s=policy['maximum_warp_window_s'],
                 translation_search_limit_m=fit.R['search_maximum_translation_m'],
                 sectors=results)
    (out/'summary.json').write_text(json.dumps(audit,indent=2,allow_nan=False)+'\n')
    return audit


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('capture',type=Path)
    cli.add_argument('out',type=Path)
    cli.add_argument('--fixture-speed-envelope',action='store_true',
                     help='offline treatment only: search T2 current + command envelope')
    cli.add_argument('--causal-warm-start',action='store_true',
                     help='offline only: retry non-convergence with the previously observed velocity')
    cli.add_argument('--oscillation-retry',action='store_true',
                     help='offline only: damp reversing ICP steps when frozen search fails to converge')
    cli.add_argument('--audit-velocity-modes',action='store_true',
                     help='offline only: record weak and strong directions without changing the fitter')
    cli.add_argument('--task-only-support',action='store_true',
                     help='do not consume beams for anchors the task-only observer cannot ingest')
    args = cli.parse_args()
    score_capture(args.capture.resolve(),args.out.resolve(),fixture_speed_envelope=args.fixture_speed_envelope,
                  causal_warm_start=args.causal_warm_start,oscillation_retry=args.oscillation_retry,
                  audit_velocity_modes=args.audit_velocity_modes,task_only_support=args.task_only_support)


if __name__ == '__main__':
    main()
