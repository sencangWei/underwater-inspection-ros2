"""Observe native fused poses and query a local 3D route. No actuation."""
from collections import Counter
import json
from pathlib import Path
import sys
import time
from xml.etree import ElementTree
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from local_mapping_odom import ODOM
from local_passage import local_grid
from dwb_shadow.near_field import check_motion
from rolling_motion import SPEED_MPS
from probability_stream import ProbabilityMap, events, integrate, save_grid
from risk_route import plan
from stereo_rig import read_stereo_rig


def forward_goal(position,forward):
    axis=np.array(forward,dtype=float)
    axis[2]=0.
    if not np.isfinite(axis).all() or np.linalg.norm(axis)<.5:
        raise ValueError('undefined horizontal heading')
    return position+.5*axis/np.linalg.norm(axis)


def assess(volume,pos,forward):
    """Compare 50 cm targets in the horizontal body frame, with zero-drift probe checks."""
    goal=forward_goal(pos,forward)
    grid=local_grid(volume,pos,goal,frame=ODOM)
    dx,dy=(goal-pos)[:2]
    yaw=np.arctan2(dy,dx)
    port=np.array([-dy,dx,0.])
    choices={}
    for name,target in [('forward',goal),('port',pos+port),('starboard',pos-port)]:
        result,_=plan(grid,pos,target)
        coverage={}
        check=check_motion(grid,pos,(target-pos)[:2],np.zeros(2),yaw,SPEED_MPS,coverage=coverage)
        check['coverage']=coverage
        result.update(goal=target.tolist(),probe=check)
        choices[name]=result
    return choices


def stream(run,out,*,snapshot=False):
    scene=run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    volume=ProbabilityMap()
    out.mkdir(exist_ok=True,parents=True)
    last=0
    stats=Counter()
    with (out/'routes.jsonl').open('x',buffering=1) as log:
        for event in events(run,True,live_pillar=True,native=True):
            tick,channel,path,_=event
            integrate(volume,event,fb)
            if channel:
                continue
            with np.load(path) as packet:
                pos=packet['body_xyz']
                forward=packet['forward']
            volume.record_center(tick,volume.epoch,pos)
            if tick-last<1_000_000_000:
                continue
            last=tick
            start=time.monotonic()
            choices=assess(volume,pos,forward)
            proposal=choices.pop('forward')
            stats['queries']+=1
            stats['paths']+=int(bool(proposal['path']))
            stats['strict']+=int(proposal['strict_path'])
            proposal.update(frame=ODOM,body=pos.tolist(),sides=choices,
                            query_ms=round(1000*(time.monotonic()-start),2),
                            live=not (run/'summary.json').exists())
            log.write(json.dumps(proposal,allow_nan=False,default=lambda x:x.item())+'\n')
            if snapshot and not proposal['path'] and choices['port']['path'] and not (out/'turn').exists():
                save_grid(volume,out/'turn',frame=ODOM)
                if (out/'turn/grid.json').exists():
                    (out/'turn/proposal.json').write_text(json.dumps(proposal,default=lambda x:x.item()))
            if stats['queries']%10==0:
                print(tick,stats,flush=True)
    save_grid(volume,out,frame=ODOM)
    print(stats)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--snapshot',action='store_true',help='also save the first blocked forward query with a port candidate')
    args=parser.parse_args()
    stream(args.run,args.out,snapshot=args.snapshot)
