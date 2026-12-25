"""B0 revisit: compare raw pings and archived online strong endpoints, without refitting."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
from pathlib import Path
import json
import sqlite3
import sys
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from sensor_msgs.msg import Image

from live_opti_acoustic_cloud import RAW_FLS, BEAMS, MIN_PEAK, fls_peaks
from score_imu_rates import measure, rates
from score_live_fls import messages


def surface_score(xyz, center, radius, *, include_grid=False):
    # Fixed front 60 degrees, depths 2.00 to 5.50 m, 30 x 70 cells.
    # Geometry is used for scoring only. No modification of archived positions.
    relative = xyz[:,:2]-center
    angle = np.degrees(np.arctan2(relative[:,1],-relative[:,0]))
    depth = -xyz[:,2]
    region = (angle>=-30)&(angle<30)&(depth>=2)&(depth<5.5)
    error = np.abs(np.linalg.norm(relative,axis=1)-radius)
    accepted = region & (error<=.05)
    cells = np.column_stack(((angle[accepted]+30)/2,(depth[accepted]-2)*20))
    counts = np.zeros((70,30),dtype=int)
    ix,iy = np.floor(cells).astype(int).T
    np.add.at(counts,(iy,ix),1)
    hits = int(np.count_nonzero(counts))
    return dict(**(dict(grid=counts.tolist()) if include_grid else {}),total_cells=2100, hit_cells=hits, coverage_percent=100*hits/2100,
                points_within_5cm=int(accepted.sum()),points_in_window=int(region.sum()),
                radial_p95_cm=float(np.percentile(error[region],95)*100) if region.any() else None)


def evaluate(run, timing):
    row = measure(run, timing)
    conf = run/'config_snapshot'
    cfg = json.loads((conf/'sensor-profile.json').read_text())
    if (row['imu']['hz']!=200 or row['physics_target']!=200 or cfg['native_sonar_factors']
            or not (conf/'fls-revisit').exists() or not (conf/'control-imu-prediction').exists()
            or 'pillar_wall_pace=0.50' not in (conf/'survey-profile.txt').read_text()):
        raise ValueError('not a matched trial')
    row['fls_target'] = cfg['rate_hz']
    with (run/'pilot.jsonl').open() as stream:
        start, end = [e['source_ns'] for e in map(json.loads,stream)
                      if e['event'] in ('task_started','task_finished')]
    stamps, raw_count, points = [], [], []
    archive = run/'fls_cloud'
    with sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True) as db:
        for stamp,msg in messages(db,RAW_FLS,Image):
            if not start<=stamp<end:
                continue
            stamps.append(stamp)
            _,strength=fls_peaks(msg)
            count=int((strength>=MIN_PEAK).sum())
            raw_count.append(count)
            packet=archive/f'{stamp}.npz'
            if packet.is_file():
                with np.load(packet,allow_pickle=False) as data:
                    xyz=data['xyz']
                if len(xyz)!=count:
                    raise ValueError('archive and raw echo count differ')
                points.append(xyz)
    row['fls']=rates(stamps)
    row['fls'].update(peak_beam_percent=100*sum(raw_count)/(BEAMS*len(stamps)),
                      nonempty_pings=int(np.count_nonzero(raw_count)),integrated_pings=len(points),
                      strong_points=sum(map(len,points)),max_interval_ms=float(max(np.diff(stamps))*1e-6))
    obj=ET.parse(conf/'world.scn').find(".//static[@name='pillar_main']")
    radius=float(obj.find('dimensions').get('radius'))
    pos=np.fromstring(obj.find('world_transform').get('xyz'),sep=' ')
    spawn=yaml.safe_load((conf/'condition.yaml').read_text())['spawn_ned_m']
    center=(pos[:2]-spawn[:2])*[1,-1]
    row['surface']=surface_score(np.vstack(points),center,radius,include_grid=True)
    # Matched-trajectory sampling check only. Keep all phases to avoid picking
    # a favorable starting ping. No simulated or added points.
    if (row['fls_target']==20 and len(stamps)==len(points)
            and np.max(np.abs(np.diff(stamps)-50_000_000))<=10_000_000):
        row['decimated_coverage_percent'] = {
            str(20//step):[surface_score(np.vstack(points[k::step]),center,radius)['coverage_percent']
                           for k in range(step)] for step in (5,2,1)}
    return row


if __name__=='__main__':
    print(json.dumps(evaluate(Path(sys.argv[1]),Path(sys.argv[2])),indent=2,allow_nan=False))
