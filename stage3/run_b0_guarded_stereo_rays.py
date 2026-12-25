"""Replay B0 stereo into shadow 3D evidence and score it against simulation truth."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
from itertools import combinations
import json
from pathlib import Path
import shutil
import sqlite3
import sys
from time import perf_counter

import cv2
import numpy as np
from scipy.ndimage import label

from guarded_stereo_rays import DEPTH_LIMIT_M, STEP_M, RayGrid, free_depth, reserve_voxel_end
from local_mapping_odom import FLIP, ODOM
from reconstruct_stereo_surface import (
    PATCH_STEP_PX, STEREO_ORIENTATION_GATE_MIN, cloud_xyz, eligible_pair, read_poses, read_views, view_support,
)
from score_surface_reconstruction import (
    camera_snapshots, observable, score, surface_targets, truth_at, truth_poses,
)
from stereo_rig import read_stereo_rig

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'stage4'))
from volume_planner import CertifiedSpace, Volume


NAMES = ('lr_raw', 'multiview_margin', 'guarded_multiview', 'hits_only')
CLEARANCE_M = .55
MARGIN_M = .15
EMPTY_REFERENCE = {
    'pillar_gap': ((-.40,-2.,1.40),(.35,4.,3.50)),
    'above_pillar': ((-3.50,-2.,-.30),(3.40,4.8,.45)),
}


def prior_support(xyz, u, v, frame, earlier, fb):
    witnesses = [(other, view_support(xyz, u, v, frame, other, fb))
                 for other in earlier if eligible_pair(frame, other)]
    allowed = np.zeros(len(xyz), dtype=bool)
    for (a, m), (b, n) in combinations(witnesses, 2):
        if eligible_pair(a, b):
            allowed |= m & n
    return allowed


def geometry(frames):
    rays = []
    for view in frames:
        v,u = np.mgrid[0:view.depth.shape[0]:PATCH_STEP_PX,0:view.depth.shape[1]:PATCH_STEP_PX]
        z = view.depth[v,u]
        keep = (z > 0.) & (z <= DEPTH_LIMIT_M)
        z,u,v = z[keep],u[keep],v[keep]
        dirs = cloud_xyz(np.ones_like(z),u,v,view.k)
        world_dirs = view.rotation.apply(dirs)
        rays.append((z,u,v,dirs,world_dirs,view.center+z[:,None]*world_dirs))
    return rays


def fusion(frames, baseline, native=None, *, voxel_end_reserve=False):
    samples = geometry(frames)
    points = np.concatenate([s[-1] for s in samples] + [np.stack([f.center for f in frames])])
    lo,hi = points.min(axis=0), points.max(axis=0)
    grids = [RayGrid(lo,hi) for _ in range(3)]
    centers = np.stack([f.center for f in frames])
    ticks = np.array([f.tick for f in frames],dtype=np.int64)
    logs = []
    clouds = {name: [] for name in NAMES}
    for i, (view,(z,u,v,dirs,directions,xyz)) in enumerate(zip(frames,samples)):
        fb = view.k[0]*baseline
        confirmed = prior_support(xyz,u,v,view,frames[:i],fb)
        short = np.where(confirmed, free_depth(z,fb), 0.)
        all_hits = []
        all_depths = []
        for j,(name,grid,limits) in enumerate(zip(NAMES,grids,(z,short,short))):
            veto = grid.guard if j==2 else None
            allowed, keys = grid.prefixes(view.center,directions,limits,veto)
            hits = allowed & (confirmed if j else np.ones(len(z),dtype=bool))
            admitted_depth = np.where(allowed,limits,0.)
            if j==2 and voxel_end_reserve:
                # Apply after the full conflict decision. Shorter clearing
                # does not restore a previously rejected occupied endpoint.
                admitted_depth = reserve_voxel_end(admitted_depth,directions,grid.step)
                _,keys = grid.prefixes(view.center,directions,admitted_depth)
            grid.add_free(keys,i,centers,ticks,repeated=j==2)
            grid.add_hits(xyz[hits])
            if j==2 and native is not None:
                native.capture(view.tick,grid,last=i==len(frames)-1)
            all_hits.append(hits)
            all_depths.append(admitted_depth)
            clouds[name].append(np.c_[xyz[hits],view.rgb[v[hits],u[hits]]])
        all_hits.append(all_hits[-1])
        all_depths.append(np.zeros_like(z))
        logs.append((view.tick,dirs,z,tuple(all_hits),tuple(all_depths)))
        if (i+1)%20==0 or i+1==len(frames):
            print(f'fused {i+1}/{len(frames)} stereo views',flush=True)
    clouds['hits_only'] = clouds['guarded_multiview']
    return grids, logs, {k:np.concatenate(v) for k,v in clouds.items()}


def target_ray(origin, dirs, target):
    """First finite reference hit. Non-unit input rays preserve optical depth."""
    center, size, _, _, cylinder = target
    p = origin-center
    if not cylinder:
        axis = np.abs(dirs)>1e-12
        with np.errstate(divide='ignore',invalid='ignore'):
            d1,d2 = (-size-p)/dirs,(size-p)/dirs
        near = np.where(axis,np.minimum(d1,d2),-np.inf).max(axis=1)
        far = np.where(axis,np.maximum(d1,d2),np.inf).min(axis=1)
        miss = ((~axis)&(np.abs(p)>size)).any(axis=1)
        return np.where(~miss & (far>=np.maximum(near,0.)),np.where(near>0.,near,far),np.inf)
    radius,lo,hi = size
    A = (dirs[:,:2]**2).sum(axis=1)
    B = 2.*(dirs[:,:2]@p[:2])
    C = p[:2]@p[:2]-radius**2
    det = B*B-4.*A*C
    hit = np.full(len(dirs),np.inf)
    with np.errstate(divide='ignore',invalid='ignore'):
        for sign in (-1.,1.):
            d = (-B+sign*np.sqrt(np.maximum(det,0.)))/(2.*A)
            depth = origin[2]+d*dirs[:,2]
            pick = (det>=0.) & (A>1e-12) & (d>0.) & (depth>=lo) & (depth<=hi)
            hit = np.minimum(hit,np.where(pick,d,np.inf))
        for cap in (lo,hi):
            d = (cap-origin[2])/dirs[:,2]
            xy = p[:2]+d[:,None]*dirs[:,:2]
            pick = (np.abs(dirs[:,2])>1e-12) & (d>0.) & ((xy*xy).sum(axis=1)<=radius**2)
            hit = np.minimum(hit,np.where(pick,d,np.inf))
    return hit


def to_world(poses, tick, truth):
    p,q,_ = poses[tick]
    qref,pref = truth_at(truth,tick)
    transform = qref*FLIP.inv()*q.inv()
    return transform,pref-transform.apply(p)


def interior_depth(xyz, target):
    """Positive distance to the nearest face inside a reference solid."""
    center,dims,_,_,cylinder = target
    p = xyz-center
    if cylinder:
        r,lo,hi = dims
        return np.min(np.c_[r-np.linalg.norm(p[:,:2],axis=1),xyz[:,2]-lo,hi-xyz[:,2]],axis=1)
    return np.min(dims-np.abs(p),axis=1)


def planning_volume(grid, *, guarded=False, hits_only=False):
    cells = grid.volume(guarded=guarded,hits_only=hits_only)
    # FLU (x,y,z) -> NED (x,-y,-z), including voxel storage and outer edges.
    edge = grid.origin+np.asarray(grid.shape)*grid.step
    return Volume(cells[:,::-1,::-1],[grid.origin[0],-edge[1],-edge[2]],grid.step,'local_ned')


def cell_centers_odom(volume, state):
    indices = np.column_stack(np.where(volume.voxels==state))
    return FLIP.apply(volume.origin+(indices+.5)*volume.step)


def free_centers_odom(volume):
    return cell_centers_odom(volume,0)


def inspect(raw, source, poses, frames, volumes, clouds, logs):
    truth = truth_poses(raw)
    cfg = source/'config_snapshot'
    mount = read_stereo_rig(cfg/'robot.scn')[0]['left']
    targets = surface_targets(cfg/'world.scn')
    snapshots = camera_snapshots(raw,cfg/'robot.scn',truth,poses)
    visibility = {k:observable(t[2],t[3],snapshots) for k,t in targets.items()}
    rot, offset = to_world(poses,frames[0].tick,truth)
    world = lambda xyz: rot.apply(xyz)+offset
    metrics = {name:Counter() for name in NAMES}
    camera_deltas = []
    opportunity = 0
    for view,(tick, rays, z, accepted, limits) in zip(frames,logs):
        q,p = truth_at(truth,tick)
        camera = p+q.apply(mount.position)
        true_optical = q*mount.rotation
        true_dirs = true_optical.apply(rays)
        first = np.min(np.stack([target_ray(camera,true_dirs,t) for t in targets.values()]),axis=0)
        mapped_camera = world(view.center)
        mapped_optical = rot*view.rotation
        mapped_dirs = mapped_optical.apply(rays)
        map_first = np.min(np.stack([target_ray(mapped_camera,mapped_dirs,t) for t in targets.values()]),axis=0)
        camera_deltas.append((np.linalg.norm(mapped_camera-camera),
                              np.degrees((true_optical.inv()*mapped_optical).magnitude())))
        relevant = first<=DEPTH_LIMIT_M
        opportunity += int(relevant.sum())
        for name,hits,limit in zip(NAMES,accepted,limits):
            stats = metrics[name]
            stats['accepted_hits'] += int(hits.sum())
            stats['rays_with_free_prefix'] += int(np.count_nonzero(limit))
            stats['reference_directed_free_prefixes'] += int((relevant & (limit>0.)).sum())
            stats['endpoint_behind_reference'] += int((relevant & hits & (z>first+MARGIN_M)).sum())
            stats['prefix_behind_reference'] += int((relevant & (limit>first+MARGIN_M)).sum())
            stats['prefix_past_reference_zero_margin'] += int((relevant & (limit>first)).sum())
            stats['mapped_ray_prefix_past_reference_zero_margin'] += int((limit>map_first).sum())
            stats['mapped_ray_prefix_behind_reference'] += int((limit>map_first+MARGIN_M).sum())
            stats['near_reference_hits'] += int((relevant & hits & (np.abs(z-first)<=MARGIN_M)).sum())
    report = {}
    for name, volume in zip(NAMES,volumes):
        xyz = world(free_centers_odom(volume))
        penetration = np.zeros(len(xyz))
        by_target = {}
        for key,t in targets.items():
            depth = interior_depth(xyz,t)
            penetration = np.maximum(penetration,depth)
            by_target[key] = int((depth>0.).sum())
        # The numpy volume is in odom-NED coordinates. Required clearance includes
        # the vehicle radius and margin. Reference truth is never fed to the planner.
        certified = CertifiedSpace(volume,CLEARANCE_M)
        ids,_ = label(certified.safe)
        components = np.bincount(ids.ravel())[1:]
        path = certified.plan(tuple(FLIP.apply(poses[frames[0].tick][0])),
                              tuple(FLIP.apply(poses[frames[-1].tick][0])))
        xyzrgb = clouds[name]
        points = world(xyzrgb[:,:3])
        occupied = world(cell_centers_odom(volume,1))
        empty_occupied = {k:int(((occupied>=lo)&(occupied<=hi)).all(axis=1).sum())
                          for k,(lo,hi) in EMPTY_REFERENCE.items()}
        # Compare range of measured patches, not number of duplicate ray endpoints.
        if len(points):
            _, k = np.unique(np.floor(points/.06).astype(np.int64),axis=0,return_index=True)
            points = points[k]
        report[name] = dict(rays=dict(metrics[name]),fixed_reference_ray_denominator=opportunity,
                            occupied=int((volume.voxels==1).sum()),free=len(xyz),
                            occupied_centers_in_reference_empty_regions=empty_occupied,
                            unknown=int((volume.voxels==-1).sum()),
                            false_free_centers_inside_target=int((penetration>0.).sum()),false_free_by_target=by_target,
                            false_free_centers_deeper_than_voxel_half_diagonal=int((penetration>volume.step*np.sqrt(3.)/2).sum()),
                            deepest_false_free_center_m=float(penetration.max(initial=0.)),
                            clearance_approved=int(certified.safe.sum()),
                            largest_clearance_component=int(components.max()) if len(components) else 0,
                            first_to_last_odom_route_waypoints=len(path),
                            structure={key:score(points,t,visibility[key]) for key,t in targets.items()})
    return report,dict(camera_xyz_p50_p95_max_m=np.percentile(camera_deltas,[50,95,100],axis=0)[:,0].tolist(),
                       camera_angle_p50_p95_max_deg=np.percentile(camera_deltas,[50,95,100],axis=0)[:,1].tolist())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--orientation-gate',action='store_true',
                    help='experimental prespatial stereo texture gate (.65), not SVIn2 feature filtering')
    ap.add_argument('--native-octomap',action='store_true',
                    help='record isolated native ColorOcTree snapshots after guarded updates')
    ap.add_argument('--voxel-end-reserve',action='store_true',
                    help='reserve a half voxel diagonal in the guarded free ray prefix')
    ap.add_argument('--diagnostic-terminated-pipe',action='store_true',
                    help='diagnose the recorded prefix of an aborted cross-pipe capture, never for release')
    a = ap.parse_args()
    source,out = a.source.resolve(),a.out.resolve()
    provenance = json.loads((source/'summary.json').read_text())
    qualified = bool(provenance.get('completed') and provenance.get('trial_run_completed'))
    if (provenance.get('case')!='B0' or provenance.get('feedback_source')!='svin2'
            or not provenance.get('capture_complete')):
        ap.error('requires a completed B0 recording with admitted SVIn2 feedback')
    stop_tick = None
    if a.diagnostic_terminated_pipe:
        if qualified or not (source.name.startswith('B0_svin2_cross_pipe_survey_') and source.name.endswith('_failed')):
            ap.error('terminated-prefix mode is limited to an archived failed B0 cross-pipe survey')
        events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
        started = next((e['source_ns'] for e in events if e['event']=='task_started'), None)
        stop_tick = next((e['source_ns'] for e in events if e['event']=='run_failed'), None)
        if not started or not stop_tick or started >= stop_tick:
            ap.error('terminated capture lacks a valid original task window and failure event')
    elif not qualified:
        ap.error('requires a fully completed B0 recording outside terminated diagnostic mode')
    (raw,) = (source/'raw').glob('*.db3')
    if out.with_name(f'{out.name}_failed').exists():
        ap.error('choose a new evidence directory')
    out.mkdir(parents=True,exist_ok=False)
    try:
        cfg = out/'config_snapshot'
        cfg.mkdir()
        for name in ('condition.yaml','robot.scn','world.scn'):
            src = source/'config_snapshot'/name
            if src.is_file():
                shutil.copy2(src,cfg/name)
        cv2.setNumThreads(2)
        t = perf_counter()
        counts = Counter()
        orientation_min = STEREO_ORIENTATION_GATE_MIN if a.orientation_gate else 0.
        with sqlite3.connect(raw.as_uri()+'?mode=ro',uri=True) as db:
            poses = read_poses(db)
            if stop_tick is not None:
                poses = {tick: pose for tick, pose in poses.items() if tick < stop_tick}
            frames,baseline = read_views(db,poses,source/'config_snapshot/robot.scn',counts,
                                         orientation_min=orientation_min)
        read_s = perf_counter()-t
        if len(frames)<3:
            raise ValueError('expected three or more time-matched stereo views from B0')
        print(f'read {len(frames)} stereo views in {read_s:.2f} s',flush=True)
        t = perf_counter()
        native = None
        if a.native_octomap:
            from guarded_native_series import NativeSeries
            native = NativeSeries(out/'native_octomap')
        grids,logs,clouds = fusion(frames,baseline,native,voxel_end_reserve=a.voxel_end_reserve)
        native_summary = native.finish() if native is not None else None
        volumes = []
        for i,(name,g) in enumerate(zip(NAMES,(*grids,grids[-1]))):
            volume = planning_volume(g,guarded=i>=2,hits_only=i==3)
            volume.write(out/f'{name}_volume.npz',f'B0 experimental native-stereo {name}; no controls')
            volumes.append(volume)
            xyzrgb = clouds[name]
            if name!='hits_only':
                np.savez_compressed(out/f'{name}_color_samples.npz',xyz=xyzrgb[:,:3],
                                    rgb=xyzrgb[:,3:].astype(np.uint8),frame=ODOM)
        fusion_s = perf_counter()-t
        print('saved candidate maps; starting independent reference scoring',flush=True)
        t = perf_counter()
        result, pose_delta = inspect(raw,source,poses,frames,volumes,clouds,logs)
        report = dict(source=str(source),views=len(frames),feedback='svin2',scope='offline shadow; no controller',
                      source_completed=qualified, terminated_prefix_cutoff_ns=stop_tick,
                      parameters=dict(optical_depth_limit_m=DEPTH_LIMIT_M, voxel_m=STEP_M,
                                      clearance_m=CLEARANCE_M, reference_optical_depth_margin_m=MARGIN_M,
                                      orientation_min=orientation_min,
                                      free_endpoint_voxel_reserve_m=np.sqrt(3.)*STEP_M/2 if a.voxel_end_reserve else 0.),
                      truth_role='post-fusion evaluation only: first ray-hit at each truth sensor pose; first-frame gauge for map',
                      truth_scope='finite core cylinders and axis-aligned crate only; no seafloor, panel or whole-scene safety claim',
                      timing_s=dict(read_and_stereo=read_s,fusion_and_save=fusion_s,reference_scoring=perf_counter()-t),
                      counts=dict(counts),gauged_camera_error=pose_delta,profiles=result,
                      native_octomap=None if native_summary is None else 'native_octomap/summary.json')
        if source.name.startswith('B0_svin2_cross_pipe_survey_'):
            from pipe_view_coverage import pipe_view_coverage
            events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
            started = next(e['source_ns'] for e in events if e['event']=='task_started')
            finished = next(e['source_ns'] for e in events if e['event'] in ('task_finished','run_failed'))
            report['probe_view_coverage'] = pipe_view_coverage(frames,baseline,started,finished)
        (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        print(json.dumps({k:v['rays'] for k,v in result.items()},indent=2))
    except Exception:
        out.rename(out.with_name(f'{out.name}_failed'))
        raise


if __name__=='__main__':
    main()
