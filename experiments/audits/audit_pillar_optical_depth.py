"""Sample raw stereo and audit why visible central pillar faces did or did not yield depth."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3

import cv2
import numpy as np

from reconstruct_stereo_surface import read_poses, read_views, x_texture
from score_surface_reconstruction import surface_targets, truth_at, truth_poses
from stereo_rig import read_stereo_rig

SECTORS = {'front':(-1.,0.),'east':(0.,1.),'rear':(1.,0.)}


def audit_regions(ray, camera, center, radius, depths):
    """Analytic ray masks are for offline measurement scoring, never reconstruction."""
    offset = camera[:2]-center[:2]
    a = np.einsum('ij,ij->i',ray[:,:2],ray[:,:2])
    b = ray[:,:2]@offset
    disc = b*b-a*(offset@offset-radius*radius)
    z = np.divide(-b-np.sqrt(np.maximum(disc,0)),a,out=np.zeros_like(a),where=a>1e-8)
    hit = camera+z[:,None]*ray
    incidence = np.einsum('ij,ij->i',hit[:,:2]-center[:2],-ray[:,:2])/(radius*np.sqrt(a).clip(1e-8))
    valid = (disc>0)&(z>.7)&(hit[:,2]>depths[0]+.25)&(hit[:,2]<depths[1]-.25)
    return z, {'center':valid&(incidence>=.8),'rim':valid&(incidence>=.15)&(incidence<.50)}


def select_snapshots(poses, truth, mount, center):
    ranks = {k:[] for k in SECTORS}
    for tick in sorted(poses)[::4]:
        try:
            rot, pos = truth_at(truth, tick)
        except ValueError:
            continue
        camera = pos+rot.apply(mount.position)
        ray = rot*mount.rotation
        rel = camera[:2]-center[:2]
        dist = np.linalg.norm(rel)
        if not 1.55<dist<2.55:
            continue
        for name, direction in SECTORS.items():
            angle = np.arccos(np.clip(rel@np.asarray(direction)/dist,-1,1))
            if angle < .30:
                ranks[name].append((angle+abs(2.12-dist)*.15,tick,camera,ray))
    result = {}
    for key, options in ranks.items():
        chosen = []
        for _, tick, camera, ray in sorted(options,key=lambda item:item[0]):
            if all(abs(tick-r)>1.1e9 for r in chosen):
                result[tick] = key,camera,ray
                chosen.append(tick)
                if len(chosen)==3:
                    break
    return result


def measure(frame, pose, center, radius, depth_extent):
    sector, camera, rot = pose
    fx,fy,cx,cy = frame.k
    v,u = np.mgrid[0:frame.depth.shape[0]:4,0:frame.depth.shape[1]:4]
    ray = rot.apply(np.stack(((u-cx)/fx,(v-cy)/fy,np.ones_like(u)),axis=-1).reshape(-1,3))
    expected, regions = audit_regions(ray,camera,center,radius,depth_extent)
    got = frame.depth[v,u].ravel()
    has_depth = got>0.
    agrees = has_depth & (abs(got-expected)<=.15)
    texture = x_texture(cv2.cvtColor(frame.rgb,cv2.COLOR_RGB2GRAY),0.)[v,u].ravel()
    return dict(sector=sector,tick_ns=frame.tick,actual_camera_depth_m=camera[2],
                optical_axis_ned=rot.apply((0,0,1)).tolist(),
                **{name:dict(samples=int(region.sum()),texture_pass=int((region&texture).sum()),
                             stereo_depth=int((region&has_depth).sum()),depth_agrees=int((region&agrees).sum()))
                   for name,region in regions.items()})


def inspect(source):
    (db,) = (source/'raw').glob('*.db3')
    scene = source/'config_snapshot'
    center,(radius,lo,hi),*_ = surface_targets(scene/'world.scn')['pillar_main']
    truth = truth_poses(db)
    mount = read_stereo_rig(scene/'robot.scn')[0]['left']
    cv2.setNumThreads(2)
    with sqlite3.connect(f'{db.resolve().as_uri()}?mode=ro', uri=True) as sql:
        poses = read_poses(sql)
        selected = select_snapshots(poses,truth,mount,center)
        frames,_ = read_views(sql,{k:poses[k] for k in selected},scene/'robot.scn',Counter())
    if not frames:
        raise ValueError('no common source stereo and qualifying physical viewpoints')
    result = [measure(f,selected[f.tick],center,radius,(lo,hi)) for f in frames]
    return dict(scope='sampled stereo frames, simulation truth for pixel audit only',
                camera_sectors=dict(SECTORS),depth_agreement_tolerance_m=.15, stride_pixels=4,frame_rows=result)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    with a.output.open('x') as f:
        json.dump(inspect(a.source),f,indent=2)
        f.write('\n')
