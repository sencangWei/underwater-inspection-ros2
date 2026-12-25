"""Score completed paired B0 pier replays. Truth and scene geometry are evaluation-only."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
import csv
import json
from pathlib import Path
import sqlite3
import sys
from xml.etree import ElementTree

import numpy as np

STAGE = Path(__file__).resolve().parents[1]
NAV = STAGE.parent / 'evidence/phase3/dual-piers-20261212/trials/site59/research51/nav-fixed'
sys.path[:0] = [str(STAGE), str(NAV)]
from audit import axis_errors
from orbit_audit import acoustic_audit
from paired_score import score, read
from score_live_fls import messages, metrics, Odometry, yaw


def task_clock(stamps, start, events, finish):
    """Subtract elapsed parts of pauses, freezing route progress inside each."""
    progress = stamps - start
    paused = np.zeros(len(stamps), dtype=bool)
    total = 0
    for e in events:
        if e['event'] != 'tracking_resumed':
            continue
        stop = e['source_ns']
        begin = stop - e['pause_ns']
        if not start <= begin < stop <= finish['source_ns']:
            continue
        progress -= np.clip(stamps - begin, 0, stop - begin)
        paused |= (stamps >= begin) & (stamps < stop)
        total += stop - begin
    if total != finish['paused_ns']:
        raise ValueError('incomplete capture pause history')
    return progress / 1e9, paused


def truth_direction(run, stamps):
    scene = ElementTree.parse(run/'config_snapshot/world.scn')
    node = scene.find(".//static[@name='pillar_main']/world_transform")
    center = np.fromstring(node.attrib['xyz'], sep=' ')[:2]
    db = sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro', uri=True)
    try:
        samples = []
        for t, msg in messages(db, '/bluerov2/odometry', Odometry):
            if msg.header.frame_id != 'world_ned':
                raise ValueError('truth and pier coordinates must share world_ned')
            p = msg.pose.pose.position
            samples.append((t, p.x, p.y, yaw(msg)))
    finally:
        db.close()
    ticks, x, y, heading = np.array(samples).T
    if np.any(np.diff(ticks) <= 0) or stamps[0] < ticks[0] or stamps[-1] > ticks[-1]:
        raise ValueError('truth timestamps do not cover the task')
    delta = np.column_stack([np.interp(stamps, ticks, v) for v in (x,y)]) - center
    radius = np.linalg.norm(delta, axis=1)
    if np.any(radius < 1e-6):
        raise ValueError('undefined radial direction')
    return delta/radius[:, None], np.rad2deg(np.interp(stamps, ticks, np.unwrap(heading)))


def section(diff, unit, heading, active, mask):
    if not mask.any():
        return dict(n=0)
    e = diff[mask]
    u = unit[mask]
    h = heading[mask]
    az = np.rad2deg(np.unwrap(np.arctan2(u[:,1], u[:,0])))
    radial = np.sum(e*u, axis=1)
    tangent = e[:,1]*u[:,0] - e[:,0]*u[:,1]
    return dict(n=len(h), first_active_s=float(active[mask][0]), last_active_s=float(active[mask][-1]),
                true_heading_span_deg=float(np.ptp(h)), true_heading_change_deg=float(h[-1]-h[0]),
                true_orbit_span_deg=float(np.ptp(az)), true_orbit_change_deg=float(az[-1]-az[0]),
                horizontal=metrics(np.linalg.norm(e, axis=1)), radial=metrics(abs(radial)),
                tangential=metrics(abs(tangent)), first_error_cm=float(100*np.linalg.norm(e[0])),
                last_error_cm=float(100*np.linalg.norm(e[-1])),
                endpoint_drift_cm=float(100*np.linalg.norm(e[-1]-e[0])))


def evaluate(run, out):
    capture = json.loads((run/'summary.json').read_text())
    if not (capture['capture_complete'] and capture['completed']
            and capture['process_exit']['bag'] == capture['process_exit']['sensor_bag'] == 0
            and (run/'raw/metadata.yaml').is_file()):
        raise ValueError('only sealed, completed B0 sensor captures can be scored')
    commands = []
    for arm in ('off', 'on'):
        summary = json.loads((out/arm/'summary.json').read_text())
        if not summary['completed'] or any(summary['process_exit'].values()):
            raise ValueError(f'incomplete {arm} replay')
        cmd = json.loads((out/arm/'command.json').read_text())
        if cmd['truth_or_actuation_replayed']:
            raise ValueError('invalid estimator input')
        commands.append(cmd)
    if commands[0]['candidate_sha256'] != commands[1]['candidate_sha256']:
        raise ValueError('different native binaries')
    if [cmd['env']['B0_FLS_FRONT'] for cmd in commands] != ['0','1']:
        raise ValueError('unexpected FLS switches')
    if not all(cmd['env'].get('B0_FLS_ORBIT') == '1' for cmd in commands):
        raise ValueError('requires orbit mode for both replays')
    if commands[0]['player']!=commands[1]['player']:
        raise ValueError('mismatched bag player settings')
    pair = score(run, out/'off', out/'on')
    if any(pair[name]['task_count']!=pair['common_task'] for name in ('original','review','online')):
        raise ValueError('not all captured task stamps are shared by the three trajectories')
    for arm in ('off','on'):
        if '[FRAME_SYNC_DROP]' in (out/arm/'native.log').read_text(errors='replace'):
            raise ValueError(f'{arm} lost stereo frames during replay')
    events = read(run/'pilot.jsonl')
    start = pair['task_start_ns']
    finish, = [e for e in events if e['event']=='task_finished']
    end = finish['source_ns']
    result = dict(run=run.name, task_start_ns=start, task_end_ns=end, anchor_ns=pair['anchor_ns'],
                  capture_paused_s=finish['paused_ns']/1e9, active_s=(end-start-finish['paused_ns'])/1e9,
                  common_task=pair['common_task'], capture_online_xy=pair['online']['xy'],
                  capture_losses=finish['loss_count'], playback_rate=float(commands[0]['player'][
                  commands[0]['player'].index('--rate')+1]))
    stamps = None
    for arm, key in [('off','original'),('on','review')]:
        axes = axis_errors(run, out/arm, pair['anchor_ns'], start, end)
        rows = np.genfromtxt(out/arm/'task-errors.csv', names=True, delimiter=',')
        ns = rows['source_ns'].astype(np.int64)
        if len(ns) != pair['common_task'] or (stamps is not None and not np.array_equal(stamps,ns)):
            raise ValueError('missing paired native timestamps')
        if not np.isclose(axes['horizontal']['p95_cm'],pair[key]['xy']['p95_cm'],atol=1e-7,rtol=0):
            raise ValueError('independent full task P95 mismatch')
        if stamps is None:
            stamps = ns
            active, paused = task_clock(ns, start, events, finish)
            unit, heading = truth_direction(run, ns)
            upper = (active >= 34) & (active < 94) & ~paused
            lower = (active >= 112) & (active < 172) & ~paused
            labels = np.select([paused,upper,lower],['pause','upper','lower'],default='transfer')
            columns = dict(source_ns=ns, elapsed_s=(ns-start)/1e9, active_s=active, segment=labels,
                           truth_yaw_deg=heading, truth_x_m=rows['truth_x_m'], truth_y_m=rows['truth_y_m'])
            result['max_output_interval_ms'] = float(np.max(np.diff(ns))/1e6)
        diff = np.column_stack([rows['dx_cm'], rows['dy_cm']])/100
        result[arm] = dict(full=section(diff,unit,heading,active,np.ones(len(ns),bool)),
                           upper=section(diff,unit,heading,active,upper),
                           lower=section(diff,unit,heading,active,lower),
                           paused=axes['during_capture_pauses'], valid_horizontal=axes['valid_horizontal'])
        columns[arm+'_xy_cm'] = rows['horizontal_cm']
        columns[arm+'_radial_cm'] = np.sum(diff*unit,axis=1)*100
        columns[arm+'_tangential_cm'] = (diff[:,1]*unit[:,0]-diff[:,0]*unit[:,1])*100
    result['acoustic']=acoustic_audit(run,out,events,start,finish,task_clock,stamps,active)
    first=result['acoustic']['verification']['factor_elapsed_s'][0]
    before=columns['elapsed_s']<first
    result['pre_factor_max_pair_separation_cm']=float(np.max(np.hypot(
        columns['on_radial_cm'][before]-columns['off_radial_cm'][before],
        columns['on_tangential_cm'][before]-columns['off_tangential_cm'][before])))
    for arm in ('on','off'):
        result[arm]['after_first_factor']=metrics(columns[arm+'_xy_cm'][~before]/100)
    with (out/'orbit.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(columns)
        writer.writerows(zip(*columns.values()))
    (out/'orbit.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('out',type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.run,args.out),indent=2))
