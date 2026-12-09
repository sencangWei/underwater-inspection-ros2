"""Record a pipe underpass from saved occupancy, plus unknown and 2D controls."""

import argparse
import csv
import json
import math
from pathlib import Path
from shutil import copyfile

import numpy as np

from pipe_underpass import segment_to_segment
from run_pipe_underpass_demo import SCENE, plot
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


def make_fixture(scene, step=.05):
    """Independent fixture-side voxelization, not an input to the path search."""
    lower,upper = np.asarray(scene['bounds_ned_m'], dtype=float).T
    anchor = np.asarray(scene['start_ned_m'], dtype=float)
    lo = np.ceil((lower+.5*step-anchor)/step-1e-9).astype(int)
    hi = np.floor((upper-.5*step-anchor)/step+1e-9).astype(int)
    axes = [x+step*np.arange(a,b+1) for x,a,b in zip(anchor,lo,hi)]
    n,e,d = np.meshgrid(*axes,indexing='ij',sparse=True)
    pipe = scene['pipe']
    a,b = map(np.asarray,(pipe['axis_start_ned_m'],pipe['axis_end_ned_m']))
    u = b-a
    t = np.clip(((n-a[0])*u[0]+(e-a[1])*u[1]+(d-a[2])*u[2])/(u@u),0.,1.)
    distance = np.sqrt((n-a[0]-t*u[0])**2+(e-a[1]-t*u[1])**2+(d-a[2]-t*u[2])**2)
    cells = np.where(distance <= pipe['radius_m']+.5*math.sqrt(3.)*step,OCCUPIED,FREE)
    return Volume(cells,anchor+step*(lo-.5),step,'local_ned')


def mask_passage(volume, scene, kind):
    a = scene['pipe']['axis_start_ned_m']
    n = volume.origin[0]+volume.step*(np.arange(volume.voxels.shape[0])+.5)
    d = volume.origin[2]+volume.step*(np.arange(volume.voxels.shape[2])+.5)
    cells = volume.voxels.copy()
    valid = (cells == FREE)
    if kind == 'unknown':
        missing = (abs(n[:,None,None]-a[0]) < .35) & (d[None,None,:] > a[2])
        cells[valid & missing] = UNKNOWN
    elif kind == 'blocked':
        cells[valid & (d[None,None,:] >= scene['blocked_depth_max_m'])] = OCCUPIED
    else:
        raise ValueError('unknown fixture variant')
    return Volume(cells,volume.origin,volume.step,'local_ned')


def run_case(volume, scene, fixed_depth=False):
    body,margin = scene['robot_radius_m'],scene['margin_m']
    cert = CertifiedSpace(volume,body+margin)
    waypoints = cert.plan(scene['start_ned_m'],scene['goal_ned_m'],fixed_depth=fixed_depth)
    result = dict(status='planned' if waypoints else 'no_route',path_ned_m=waypoints,
                  certified_free_voxels=int(cert.safe.sum()))
    if not waypoints:
        return result
    pipe = scene['pipe']
    a,b = pipe['axis_start_ned_m'],pipe['axis_end_ned_m']
    edges = list(zip(waypoints,waypoints[1:]))
    depth = [p[2]+(q[2]-p[2])*(a[0]-p[0])/(q[0]-p[0]) for p,q in edges
             if p[0]!=q[0] and min(p[0],q[0])<=a[0]<=max(p[0],q[0])]
    result.update(min_obstacle_clearance_m=min(segment_to_segment(p,q,a,b) for p,q in edges)
                  -pipe['radius_m']-body, max_depth_m=max(p[2] for p in waypoints),
                  length_m=sum(math.dist(p,q) for p,q in edges),under_pipe_depth_m=min(depth),
                  all_segments_clear=all(cert.edge_free(p,q) for p,q in edges))
    return result


def run(source, out):
    out.mkdir(parents=True,exist_ok=False)
    snapshot = out/'config_snapshot'
    snapshot.mkdir()
    copyfile(source,snapshot/'pipe.json')
    scene = json.loads((snapshot/'pipe.json').read_text())
    complete = make_fixture(scene)
    variants = {'pipe':complete, 'unknown':mask_passage(complete,scene,'unknown'),
                'blocked':mask_passage(complete,scene,'blocked')}
    for label,v in variants.items():
        v.write(snapshot/f'{label}.npz',f'known synthetic pipe fixture: {label}')
    # Reload, exactly as a downstream consumer would.
    volumes = {k:Volume.read(snapshot/f'{k}.npz') for k in variants}
    cases = {'fixed_depth':run_case(volumes['pipe'],scene,fixed_depth=True),
             'underpass':run_case(volumes['pipe'],scene),
             'unknown_underpass':run_case(volumes['unknown'],scene),
             'blocked_underpass':run_case(volumes['blocked'],scene)}
    route = cases['underpass']
    ok = (route['status']=='planned' and route['all_segments_clear']
          and route['min_obstacle_clearance_m'] > scene['margin_m']
          and route['path_ned_m'][-1] == tuple(scene['goal_ned_m'])
          and all(cases[k]['status']=='no_route' for k in ('fixed_depth','unknown_underpass','blocked_underpass')))
    report = dict(scope='known synthetic three-state voxel inputs; no sensors, ROS feedback or control',
                  shape=complete.voxels.shape,resolution_m=complete.step,scene=scene,cases=cases,passed=ok)
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    with (out/'route.csv').open('x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['north_m','east_m','depth_m'])
        writer.writerows(route['path_ned_m'])
    (out/'run.log').write_text(report['scope']+'\n'+'\n'.join(f'{k}: {v["status"]}' for k,v in cases.items())+'\n')
    plot(report,out/'pipe_underpass.png')
    return ok


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--scene',type=Path,default=SCENE)
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    raise SystemExit(0 if run(args.scene,args.out) else 1)
