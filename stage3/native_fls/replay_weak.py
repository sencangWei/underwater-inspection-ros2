"""Paired B0 sweep diagnostics. No scene geometry or control output."""
from collections import Counter
import json
from pathlib import Path
import sys
from xml.etree import ElementTree
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from native_fls.live_detour import SIDE_SPEED, probe, events, integrate, ProbabilityMap, local_grid, ODOM, read_stereo_rig
from native_fls.audit_clearance import inputs,guard


def compare(run,folder,*,islands=False):
    scene=run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    end=next(q['source_ns'] for q in map(json.loads,(run/'pilot.jsonl').read_text().splitlines()) if q['event']=='task_finished')
    queries={r['t']:r for r in map(json.loads,(folder/'diagnostics.jsonl').read_text().splitlines()) if r['t']<end}
    if islands:
        frozen={q['stamp']:q['weighted'] for q in json.loads((folder/'paired-weak.json').read_text())}
        if frozen.keys()!=queries.keys():
            raise ValueError('recorded query timestamps differ')
    volume=ProbabilityMap(check_isolation=True)
    streams=inputs(run)
    rows=[]
    for event in events(run,False,native=True):
        t,ch,path,_=event
        if t>=end:break
        integrate(volume,event,fb)
        if ch:continue
        with np.load(path) as p:
            pose_only=not len(p['xyz'])
            pos=p['body_xyz']
            yaw=np.arctan2(*p['forward'][1::-1])
        if not pose_only:
            volume.record_center(t,volume.epoch,pos)
        if t not in queries:continue
        grid=local_grid(volume,pos,pos+[1,0,0],frame=ODOM)
        def check(drift,weighted):
            return probe(grid,pos,[np.sin(yaw),-np.cos(yaw)],drift,yaw,limit=SIDE_SPEED,
                         retreat=True,reconcile=True,damped=True,weight_isolated=weighted)['reason']
        if islands:
            status,drift=guard(streams,t,yaw)
            current=check(drift,True) if drift is not None else status
            rows.append(dict(stamp=t,old=frozen[t],weighted=current))
            continue
        if check(np.zeros(2),False)!=queries[t]['reason']:
            raise RuntimeError(f'baseline mismatch {t}')
        status,drift=guard(streams,t,yaw)
        pair=[check(drift,w) for w in (False,True)] if drift is not None else [status,status]
        if pair[0]!=pair[1] and pair!=['unknown_new','clear']:
            raise RuntimeError(f'unexpected veto change {pair}')
        rows.append(dict(stamp=t,old=pair[0],weighted=pair[1]))
    assert rows and len(rows)==len(queries)
    output='paired-islands.json' if islands else 'paired-weak.json'
    (folder/output).write_text(json.dumps(rows,indent=2))
    print(Counter((q['old'],q['weighted']) for q in rows))


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--islands',action='store_true',help='Compare against frozen weighted decisions from paired-weak.json')
    compare(**vars(parser.parse_args()))
