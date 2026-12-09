"""Convert observed native OctoMap leaves to a conservative planning volume."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


MAX_CELLS = 8_000_000


def load_leaves(path, resolution, frame):
    if frame != 'stage3_map' or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('expected the estimated stage3_map Z-up octree')
    bounds = []
    with path.open() as f:
        for row in csv.DictReader(f):
            x,y,z,size = (float(row[k]) for k in ('x_m','y_m','z_m','size_m'))
            if not all(map(math.isfinite,(x,y,z,size))) or size <= 0 or row['occupied'] not in ('0','1'):
                raise ValueError('invalid observed octree leaf')
            center = np.array([x,-y,-z])
            scaled = np.stack((center-.5*size,center+.5*size))/resolution
            grid = np.rint(scaled).astype(np.int64)
            extent = grid[1]-grid[0]
            if (not np.allclose(scaled,grid,atol=1e-3,rtol=0) or not np.all(extent == extent[0])
                    or extent[0] <= 0 or int(extent[0]) & (int(extent[0])-1)):
                raise ValueError('leaf extent does not align to the native octree lattice')
            bounds.append((*grid,int(row['occupied'])))
    if not bounds:
        raise ValueError('no observed octree leaves')
    lo = np.min([a for a,_,_ in bounds],axis=0)
    hi = np.max([b for _,b,_ in bounds],axis=0)
    shape = tuple(int(x) for x in hi-lo)
    if math.prod(shape) > MAX_CELLS:
        raise ValueError('requested 3D region exceeds the bounded uniform voxel export')
    cells = np.full(shape,UNKNOWN,dtype=np.int8)
    for a,b,value in bounds:
        region = cells[tuple(slice(start,stop) for start,stop in zip(a-lo,b-lo))]
        if np.any(region != UNKNOWN):
            raise ValueError('observed octree leaves overlap')
        region[:] = OCCUPIED if value else FREE
    return Volume(cells,lo*resolution,resolution,'local_ned')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--leaves',type=Path,required=True)
    p.add_argument('--frame',required=True)
    p.add_argument('--resolution',type=float,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--start',type=float,nargs=3)
    p.add_argument('--goal',type=float,nargs=3)
    p.add_argument('--clearance',type=float,default=.55,help='robot radius plus additional map margin')
    a = p.parse_args()
    if (a.start is None) != (a.goal is None):
        p.error('supply both endpoints, or neither to audit the volume')
    v = load_leaves(a.leaves,a.resolution,a.frame)
    cert = CertifiedSpace(v,a.clearance)
    a.out.mkdir(parents=True,exist_ok=False)
    v.write(a.out/'estimated_volume.npz','native grid expanded from observed OctoMap leaves')
    report = dict(input_frame=a.frame,output_frame='local_ned',
                  coordinate_contract='local X,-Y,-Z, unchanged origin; depth datum is local',
                  leaves=str(a.leaves.resolve()), shape=v.voxels.shape,resolution_m=v.step,
                  unknown=int(np.count_nonzero(v.voxels==UNKNOWN)),free=int(np.count_nonzero(v.voxels==FREE)),
                  occupied=int(np.count_nonzero(v.voxels==OCCUPIED)),
                  certified_free=int(cert.safe.sum()),clearance_m=a.clearance,
                  planning='not requested',published_controls=False)
    if a.start is not None:
        route = cert.plan(a.start,a.goal)
        report.update(path_ned_m=route,planning='planned' if route else 'no_route')
    (a.out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    (a.out/'run.log').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
