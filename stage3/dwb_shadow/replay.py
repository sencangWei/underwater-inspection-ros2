"""Independent DWB snapshot queries. Zero initial velocity and yaw, no actuation."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree
import numpy as np
from scipy.ndimage import maximum_filter

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from local_passage import local_grid
from probability_stream import events, integrate, ProbabilityMap
from stereo_rig import read_stereo_rig
from risk_route import search


def project(grid, pos):
    """Use the same fixed-depth band and suspect veto as the four-way test."""
    state = grid['state']
    z = grid['origin'][2] + np.arange(state.shape[2])*.1
    slab = (z+.1 > pos[2]-.42) & (z <= pos[2]+.32)
    suspect = grid['measured'] & (grid['log_odds'] >= np.log(.85/.15))
    blocked = ((state == 1) | suspect)[:, :, slab].any(2)
    free = (state[:, :, slab] == 0).all(2)
    # Fixed heading. Pre-expand occupied cells once for DWB BaseObstacle.
    hard = maximum_filter(blocked, size=(11, 13), mode='constant', cval=1)
    return np.where(hard, 254, np.where(free, 0, 255)).astype('u1')


def window(grid, pos, row, unknown):
    costs = project(grid, pos)
    # Preserve grid phase while translating to the fixed plugin buffer.
    index = np.floor((pos[:2]-grid['origin'][:2])/.1).astype(int)
    lo = 40-index
    hi = lo+costs.shape
    if np.any(lo < 0) or np.any(hi > 80):
        raise ValueError('snapshot exceeds fixed probe')
    offset = lo*.1-4.-grid['origin'][:2]
    path = np.asarray(row['path'])[:, :2]+offset
    cells = np.full((80,80),254,'u1')
    cells[lo[0]:hi[0],lo[1]:hi[1]] = np.where(costs==255,unknown,costs)
    return cells, pos[:2]+offset, path


def recorded(run):
    scene = run/'config_snapshot/robot.scn'
    _, baseline = read_stereo_rig(scene)
    cam = ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb = baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    ticks = {r['map_stamp'] for r in map(json.loads, (run/'pilot.jsonl').read_text().splitlines())
             if r['event']=='local_gate' and r['map_stamp']}
    plans = {r['stamp']:r for r in map(json.loads,(run/'local_plans.jsonl').read_text().splitlines())}
    volume = ProbabilityMap()
    for event in events(run, False, include_body=True):
        integrate(volume, event, fb)
        t, channel = event[:2]
        if channel or t not in ticks:
            continue
        row = plans[t]
        pos = np.array(row['start'])
        grid = local_grid(volume, pos, row['goal'])
        for mode, unknown in [('strict',255),('risk',180),('open',0)]:
            cells, xy, path = window(grid, pos, row, unknown)
            yield f'{mode}_{t}', cells, xy, path
        ticks.remove(t)
        if not ticks:
            break
    if ticks:
        raise ValueError('missing map timestamps')


def fixtures():
    for name in ('straight','port','starboard','sealed'):
        raw = np.zeros((80,80),bool)
        if name != 'straight':
            raw[47, 18 if name=='port' else 39:42 if name=='port' else 62] = True
        cells = maximum_filter(raw,size=(11,13)).astype('u1')*254
        if name=='sealed':
            cells[:] = 254
        cost = np.where(cells==0,1.,np.inf)
        route = search(cost[:,:,None],(40,40,0),(59,40,0))
        if not route:
            assert name=='sealed'
            route = [(i,40,0) for i in range(40,60)]
        path = np.array(route)[:,:2]*.1-3.95
        yield name,cells,np.array([.05,.05]),path
        if name in ('port','starboard'):
            yield 'long_'+name,cells,np.array([.05,.05]),path


def evaluate(binary, cases):
    lines = []
    meta = {}
    for key,cells,pos,path in cases:
        if len(path)<2 or not np.isfinite(path).all():
            raise ValueError(key)
        # On the 10 cm grid, restrict the goal critic to a local subgoal.
        # Retain the long-path baseline to expose wrong-way first commands.
        if not key.startswith('long_'):
            path = path[:6]
        meta[key] = dict(start=pos.tolist(), path_xy=path.tolist(), start_cost=int(cells[40,40]))
        fields = [key,80,80,.1,-4,-4,*pos,len(path),*path.ravel(),*cells.T.ravel()]
        lines.append(' '.join(map(str,fields)))
    result = subprocess.run([binary,'--ros-args','--params-file',str(HERE/'humble.yaml'),
                             '--log-level','fatal'], text=True,input='\n'.join(lines)+'\n',
                            capture_output=True,timeout=40,
                            env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='214'))
    if result.returncode:
        raise RuntimeError((result.returncode,result.stderr[-800:]))
    for line in result.stdout.splitlines():
        if not line.startswith('RESULT '):
            continue
        _,key,status,*rest = line.split()
        data=meta[key]
        data['status']=status
        if status=='OK':
            x,y,w,ms=map(float,rest)
            if not np.isfinite([x,y,w,ms]).all() or np.hypot(x,y)>.050001 or abs(w)>1e-6:
                raise ValueError(line)
            data.update(vx=x,vy=y,ms=ms)
        else:
            data['reason']=' '.join(rest)
    if not all('status' in row for row in meta.values()):
        raise RuntimeError('incomplete DWB output')
    return meta


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary',type=Path)
    parser.add_argument('run',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    data=evaluate(args.binary,fixtures())
    for k,v in data.items():
        print(k,{a:b for a,b in v.items() if a!='path_xy'})
    data.update(evaluate(args.binary,recorded(args.run)))
    for mode in ('strict','risk','open'):
        rows=[v for k,v in data.items() if k.startswith(mode+'_')]
        print(mode,len(rows),sum(r['status']=='OK' for r in rows),
              sum(r.get('vx',0)>0 for r in rows),rows[0].get('reason',''))
    if not (data['straight']['vx'] > abs(data['straight']['vy'])
            and data['port']['vy'] > abs(data['port']['vx'])
            and -data['starboard']['vy'] > abs(data['starboard']['vx'])
            and data['sealed']['status']=='REJECT'):
        raise RuntimeError('fixture regression')
    args.out.write_text(json.dumps(data,indent=2,allow_nan=False))
