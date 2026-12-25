"""Measure actual B0 sample clocks, per-control error, and aggregate process load."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import ast
from collections import Counter
import json
from pathlib import Path
import re
import sqlite3
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from score_control_prediction import score
from score_live_fls import live_score, messages, Imu, Odometry


def rates(stamps):
    dt = np.diff(stamps)
    if len(dt)==0 or dt.min()<=0:
        raise ValueError('insufficient or nonmonotonic timestamps')
    return dict(n=len(stamps),hz=round(1e9/float(dt.mean()),4),
                interval_ms=Counter(str(float(v)*1e-6) for v in dt))


def measure(run,timing):
    conf = run/'config_snapshot'
    imu = ET.parse(conf/'robot.scn').find(".//sensor[@type='imu']")
    params = yaml.safe_load((conf/'svin2-application.yaml').read_text().split('\n',1)[1])
    hz = params['imu_params']['imu_rate']
    log = (run/'run.log').read_text(errors='replace')
    command = ast.literal_eval(next(s for s in log.splitlines() if s.startswith('START stonefish ')).removeprefix('START stonefish '))
    physics = float(command[3])
    if float(imu.get('rate'))!=hz or physics%hz:
        raise ValueError('configuration mismatch')
    events = [json.loads(s) for s in (run/'pilot.jsonl').read_text().splitlines()]
    start,end = [e['source_ns'] for e in events if e['event'] in ('task_started','task_finished')]
    with sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True) as db:
        samples = [(t,m) for t,m in messages(db,'/bluerov2/imu',Imu) if start<=t<end]
        frames = [t for t,m in messages(db,'/bluerov2/odometry',Odometry) if start<=t<end]
    data = np.array([[v.x,v.y,v.z] for _,m in samples for v in (m.angular_velocity,m.linear_acceleration)]).reshape(-1,6)
    if not np.isfinite(data).all():
        raise ValueError('invalid IMU sample')
    stamps = np.array([t for t,_ in samples])
    intervals = np.diff(stamps)
    solve = [float(ms) for t,ms in re.findall(r'\[STAGE2_VIO_SOLVE\] frame_ns=(\d+) .*?minimizer_ms=([\d.eE+-]+)',log) if start<=int(t)<end]
    cpu = json.loads(timing.read_text())
    cpu['mean_cores'] = round((cpu['user']+cpu['system'])/cpu['elapsed'],3)
    return dict(run=run.name, imu_target=hz, physics_target=physics,
                imu=rates(stamps),physics_odom=rates(frames),
                repeated_adjacent_values=int(np.all(data[1:]==data[:-1],axis=1).sum()),
                non_nominal_intervals=int(np.count_nonzero(intervals != 1_000_000_000//hz)),
                optimizer_ms_p95=float(np.percentile(solve,95)),
                cpu=cpu,live=live_score(run),control=score(run))


if __name__=='__main__':
    print(json.dumps(measure(Path(sys.argv[1]),Path(sys.argv[2])),indent=2,allow_nan=False))
