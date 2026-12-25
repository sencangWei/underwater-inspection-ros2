"""Read-only scoring of native RGB B0 exports against known static structures."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from local_mapping_odom import FLIP
from score_surface_reconstruction import (
    BOX_ROI_MARGIN_M, PILLAR_ROI_MARGIN_M, camera_snapshots, observable, score,
    source_odometry, surface_targets, truth_at, truth_poses,
)


def read_cloud(path):
    """Read just XYZ from the export's ASCII vertices, not PCL's camera footer."""
    with path.open() as f:
        if f.readline().strip() != 'ply' or f.readline().strip() != 'format ascii 1.0':
            raise ValueError('RTAB-Map export must be ASCII PLY')
        count = None
        for line in f:
            if line.startswith('element vertex '):
                count = int(line.split()[-1])
            if line.strip() == 'end_header':
                break
        else:
            raise ValueError('missing PLY header terminator')
        if count is None or count < 1:
            raise ValueError('no exported vertices')
        xyz = np.loadtxt(f,usecols=(0,1,2),max_rows=count,ndmin=2)
    if xyz.shape != (count,3) or not np.isfinite(xyz).all():
        raise ValueError('vertex extent is inconsistent with PLY header')
    return xyz


def anchor(path, odometry):
    """Use the earliest saved optimized pose with an original estimated sample."""
    rows = np.loadtxt(path,ndmin=2)
    if rows.shape[1] != 9:
        raise ValueError('expected RTAB-Map pose format 11')
    ticks = np.array(sorted(odometry),dtype=np.int64)
    for r in rows[np.argsort(rows[:,0])]:
        t = round(r[0]*1e9)
        i = int(np.searchsorted(ticks,t))
        known = ticks[max(0,i-1):i+1]
        if len(known):
            k = int(min(known,key=lambda a:abs(a-t)))
            if abs(k-t)<=1000:
                return k,Rotation.from_quat(r[4:8]),r[1:4]
    raise ValueError('no RTAB pose matches an admitted source stamp')


def sample_interval(a,b,spacing):
    return np.linspace(a,b,int(np.ceil((b-a)/spacing))+1)


def surface_samples(target, spacing=.02):
    # Match the archived scorer: side surfaces only, for structures with
    # an orientation and range specified by the simulated reference.
    center,dims,_,_,cylinder = target
    if cylinder:
        radial,lo,hi = dims
        theta,z = np.meshgrid(np.linspace(0,2*np.pi,int(np.ceil(2*np.pi*radial/spacing)),endpoint=False),
                              sample_interval(lo,hi,spacing))
        return np.c_[center[0]+radial*np.cos(theta.ravel()),center[1]+radial*np.sin(theta.ravel()),z.ravel()]
    out = []
    for axis in (0,1):
        lateral,height = np.meshgrid(sample_interval(-dims[1-axis],dims[1-axis],spacing),
                                     sample_interval(-dims[2],dims[2],spacing))
        for sign in (-1,1):
            xyz = np.zeros((lateral.size,3))
            xyz[:,axis],xyz[:,1-axis],xyz[:,2] = sign*dims[axis],lateral.ravel(),height.ravel()
            out.append(center+xyz)
    return np.concatenate(out)


def target_points(xyz,target):
    center,dims,_,_,cylinder = target
    if cylinder:
        radial,lo,hi = dims
        pick = ((xyz[:,2]>=lo)&(xyz[:,2]<=hi)
                &(np.linalg.norm(xyz[:,:2]-center[:2],axis=1)<=radial+PILLAR_ROI_MARGIN_M))
    else:
        local = np.abs(xyz-center)
        pick = ((local[:,2]<=dims[2])
                & (np.max(local[:,:2]-dims[:2],axis=1)<=BOX_ROI_MARGIN_M))
    return xyz[pick]


def run(source, poses, clouds):
    raw, = (source/'raw').glob('*.db3')
    odometry = source_odometry(raw)
    ref_trajectory = truth_poses(raw)
    tick,q_map,map_center = anchor(poses,odometry)
    q_ref,reference_center = truth_at(ref_trajectory,tick)
    world_from_map = q_ref * FLIP.inv() * q_map.inv()
    cfg = source/'config_snapshot'
    views = camera_snapshots(raw,cfg/'robot.scn',ref_trajectory,odometry)
    targets = surface_targets(cfg/'world.scn')
    visible = {k:observable(v[2],v[3],views) for k,v in targets.items()}
    surfaces = {k:cKDTree(surface_samples(v)) for k,v in targets.items()}
    result = dict(source=str(source),pose_file=str(poses),anchor_tick_ns=tick,stereo_pose_pairs=len(views),
                  scope='One saved pose fixes gauge; no ICP or truth in reconstruction. C2C is one-way map ROI to densely sampled side surfaces of named structures, not complete scene.',
                  reference_sample_step_m=.02, variants={})
    for name,path in clouds:
        xyz = world_from_map.apply(read_cloud(path)-map_center)+reference_center
        variants = {}
        for key,target in targets.items():
            metrics = score(xyz,target,visible[key])
            selected = target_points(xyz,target)
            distances = surfaces[key].query(selected)[0]
            if len(distances):
                metrics['c2c_p50_m'],metrics['c2c_p95_m']=map(float,np.percentile(distances,[50,95]))
            else:
                metrics.update(c2c_p50_m=None,c2c_p95_m=None)
            variants[key] = metrics
        result['variants'][name] = dict(cloud=str(path),points=len(xyz),targets=variants)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('poses',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--cloud',action='append',nargs=2,required=True,metavar=('LABEL','PLY'))
    a = p.parse_args()
    report = run(a.source.resolve(),a.poses.resolve(),[(name,Path(path).resolve()) for name,path in a.cloud])
    with a.out.open('x') as f:
        json.dump(report,f,allow_nan=False,indent=2)
        f.write('\n')


if __name__=='__main__':
    main()
