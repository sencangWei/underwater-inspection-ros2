"""Observed-surface B0 replay using calibrated stereo and admitted SVIn2 poses.

This module has no access to reference trajectories, scene objects, or surveyed
structure. A face is created only within an image patch that has accepted stereo
depth and repeat-view support. This is a diagnostic replay, not a control input.
"""

import argparse
from collections import Counter
from dataclasses import dataclass
from itertools import combinations
import json
from pathlib import Path
import sqlite3
from time import perf_counter

import cv2
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from local_mapping_odom import FLIP, ODOM, admitted_stamp, convert_odom, source_ns
from stereo_rig import read_stereo_rig, rectified_projection


INPUT = '/bluerov2/stereo'
ODOM_TOPIC = '/stage2/feedback/odometry'
STATUS_TOPIC = '/stage2/feedback/status'
DEPTH_RANGE_M = (.7, 7.)
VOXEL_M = .06
WITHIN_EYE_MAX_DIFF_PX = .85
# Shared with the isolated guarded-ray diagnostic. This is not an online default.
STEREO_ORIENTATION_GATE_MIN = .65
PATCH_STEP_PX = 5
MIN_NEIGHBOR_M = .12
MIN_PARALLAX_M = .025
MAX_NEIGHBOR_M = 1.2
MIN_SUPPORTS = 2


@dataclass
class View:
    tick: int
    center: np.ndarray
    rotation: Rotation
    k: tuple
    depth: np.ndarray
    rgb: np.ndarray
    epoch: str


def rows(db, topic, cls):
    for data, in db.execute('SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY timestamp', (topic,)):
        yield deserialize_message(data, cls)


def read_poses(db):
    flags = {}
    for msg in rows(db, STATUS_TOPIC, String):
        status = json.loads(msg.data)
        stamp = admitted_stamp(status)
        if stamp and status.get('clock_map_id'):
            flags[stamp] = status['clock_map_id']
    result = {}
    for msg in rows(db, ODOM_TOPIC, Odometry):
        key = source_ns(msg.header.stamp)
        if key not in flags:
            continue
        mapped = convert_odom(msg)
        p, q = mapped.pose.pose.position, mapped.pose.pose.orientation
        result[key] = (np.array((p.x,p.y,p.z)), Rotation.from_quat((q.x,q.y,q.z,q.w)), flags[key])
    if len({state[2] for state in result.values()}) > 1:
        raise ValueError('cannot merge local maps across an estimator epoch reset')
    return result


def select_keys(poses, *, dense=False):
    min_time, min_shift, min_angle = (150_000_000,.02,1.) if dense else (250_000_000,.04,2.)
    selected, last = [], None
    for tick, (p, q, epoch) in sorted(poses.items()):
        newer = last is None or epoch != last[-1] or (tick-last[0] >= min_time and (
            np.linalg.norm(p-last[1]) >= min_shift or (last[2].inv()*q).magnitude() >= np.deg2rad(min_angle)))
        if newer:
            selected.append(tick)
            last = (tick, p, q, epoch)
    return selected


def rgb_decode(msg):
    if msg.encoding != 'rgb8' or msg.step < msg.width*3:
        raise ValueError('expected packed B0 rgb8 stereo rig')
    return np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()


def stereo_matcher(fb):
    disparities = 16 * int(np.ceil((fb / DEPTH_RANGE_M[0] + 1) / 16))
    return cv2.StereoSGBM_create(minDisparity=0, numDisparities=disparities, blockSize=5,
                                P1=8*5**2, P2=32*5**2, disp12MaxDiff=1, preFilterCap=31,
                                uniquenessRatio=12, speckleWindowSize=70, speckleRange=2,
                                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def left_right_gate(left, right, texture_left, texture_right, max_diff=WITHIN_EYE_MAX_DIFF_PX):
    """left/right positive disparities defined in source-image coordinates."""
    yy, xx = np.indices(left.shape)
    finite = np.isfinite(left) & (left > 0)
    opposite = np.rint(xx - np.where(finite, left, 0)).astype(np.int32)
    in_image = (opposite >= 0) & (opposite < left.shape[1])
    opposite = np.clip(opposite, 0, left.shape[1]-1)
    partner = right[yy,opposite]
    return (finite & in_image & (partner > 0) & (np.abs(partner-left) <= max_diff)
            & texture_left & texture_right[yy,opposite])


def x_texture(gray, orientation_min=0.):
    # Match quality along the epipolar search direction, not brightness.
    slope = cv2.Sobel(gray,cv2.CV_32F,1,0,ksize=3,scale=1/8)
    gradient_rms2 = cv2.boxFilter(slope*slope,-1,(7,7))
    textured = gradient_rms2 >= 1.4**2
    if orientation_min:
        down = cv2.Sobel(gray,cv2.CV_32F,0,1,ksize=3,scale=1/8)
        yy = cv2.boxFilter(down*down,-1,(7,7))
        xy = cv2.boxFilter(slope*down,-1,(7,7))
        # Structure tensor direction coherence. Compact speckle can have
        # horizontal gradient energy but no stable direction in the patch.
        trace = gradient_rms2+yy
        direction = (gradient_rms2-yy)**2+4*xy**2
        textured &= direction >= (orientation_min*trace)**2
    return textured


def stereo_depth(left, right, fb, matcher, *, orientation_min=0.):
    gl, gr = (cv2.cvtColor(m,cv2.COLOR_RGB2GRAY) for m in (left,right))
    dl = matcher.compute(gl,gr).astype(np.float32)/16.
    dr = matcher.compute(cv2.flip(gr,1),cv2.flip(gl,1)).astype(np.float32)[:,::-1]/16.
    z = np.divide(fb,dl,out=np.zeros_like(dl),where=dl>0)
    zkeep = (z >= DEPTH_RANGE_M[0]) & (z <= DEPTH_RANGE_M[1])
    keep = zkeep & left_right_gate(dl,dr,x_texture(gl,orientation_min),x_texture(gr,orientation_min))
    return np.where(keep,z,0.), int(np.count_nonzero(zkeep)), int(np.count_nonzero(keep))


def read_views(db, poses, scene, counts, *, dense=False, orientation_min=0., depth_estimator=stereo_depth):
    mounts, baseline = read_stereo_rig(scene)
    keys = select_keys(poses,dense=dense)
    counts['admitted_odometry'] = len(poses)
    counts['sampled_key_ticks'] = len(keys)
    keep = set(keys)
    data = {side: {} for side in mounts}
    info_set = {side: {} for side in mounts}
    for side in data:
        for info in rows(db, f'{INPUT}/{side}/camera_info',CameraInfo):
            tick=source_ns(info.header.stamp)
            if tick in keep:
                if info.header.frame_id != f'bluerov2/camera_{side}':
                    raise ValueError('unexpected camera info frame')
                projection=rectified_projection(info,side,baseline)
                info_set[side][tick] = (info.width,info.height,(projection[0],projection[5],projection[2],projection[6]))
        for msg in rows(db,f'{INPUT}/{side}/image_color',Image):
            tick=source_ns(msg.header.stamp)
            if tick in info_set[side]:
                w,h,_=info_set[side][tick]
                if msg.header.frame_id != f'bluerov2/camera_{side}' or (msg.width,msg.height)!=(w,h):
                    raise ValueError('stereo image does not match its original calibration')
                data[side][tick] = rgb_decode(msg)
    keys = sorted(set(data['left']) & set(data['right']))
    frames=[]
    for tick in keys:
        left = data['left'].pop(tick)
        right = data['right'].pop(tick)
        if info_set['left'][tick]!=info_set['right'][tick]:
            raise ValueError('expected matching rectified left/right model')
        k = info_set['left'][tick][2]
        fb = k[0] * baseline
        if not frames or k!=frames[-1].k:
            matcher=stereo_matcher(fb)
        depth, raw, checked=depth_estimator(left,right,fb,matcher,orientation_min=orientation_min)
        counts['sgbm_points_in_range'] += raw
        counts['lr_texture_points'] += checked
        p,q,epoch=poses[tick]
        mount=mounts['left']
        frames.append(View(tick,p+q.apply(FLIP.apply(mount.position)),q*FLIP*mount.rotation,k,depth,left,epoch))
    return frames,baseline


def cloud_xyz(z, u, v, k):
    fx,fy,cx,cy=k
    return np.stack(((u-cx)*z/fx,(v-cy)*z/fy,z),axis=-1)


def pixel_position(xyz,k):
    fx,fy,cx,cy=k
    x,y,z=xyz.T
    safe=np.where(z>1e-6,z,1.)
    return np.column_stack((fx*x/safe+cx,fy*y/safe+cy))


def view_support(world, u, v, this, other, fb):
    optical=other.rotation.inv().apply(world-other.center)
    uv=pixel_position(optical,other.k)
    up,vp=np.rint(uv).astype(np.int32).T
    h,w=other.depth.shape
    in_bounds=(up>=0)&(up<w)&(vp>=0)&(vp<h)&(optical[:,2]>0)
    zobs=other.depth[np.clip(vp,0,h-1),np.clip(up,0,w-1)]
    viewray=world-this.center
    viewray /= np.maximum(np.linalg.norm(viewray,axis=1),1e-8)[:,None]
    displacement=other.center-this.center
    perpendicular=np.linalg.norm(np.cross(viewray,displacement),axis=1)
    # Propagate 0.5 px stereo quantization through z=fB/d, with a capped
    # allowance for reprojection and original admitted pose uncertainty.
    tol=np.clip(.055+.5*optical[:,2]**2/fb,.075,.19)
    preliminary=(in_bounds & (zobs>0) & (perpendicular>=MIN_PARALLAX_M)
                 & (np.abs(zobs-optical[:,2])<=tol))
    candidates=np.flatnonzero(preliminary)
    if not len(candidates):
        return preliminary
    dst=other.rotation.apply(cloud_xyz(zobs[candidates],up[candidates],vp[candidates],other.k))+other.center
    back=pixel_position(this.rotation.inv().apply(dst-this.center),this.k)
    consistent=np.linalg.norm(back-np.column_stack((u[candidates],v[candidates])),axis=1)<=1.6
    preliminary[candidates]=consistent
    return preliminary


def patch_faces(ids, xyz, max_edge=.12):
    """Only adjacent cells in the same corroborated view, no hole filling."""
    patterns=(
        np.stack((ids[:-1,:-1],ids[1:,:-1],ids[:-1,1:]),axis=-1),
        np.stack((ids[1:,:-1],ids[1:,1:],ids[:-1,1:]),axis=-1)
    )
    valid_cells=(ids[:-1,:-1]>=0)&(ids[1:,:-1]>=0)&(ids[:-1,1:]>=0)&(ids[1:,1:]>=0)
    faces=np.concatenate([p[valid_cells] for p in patterns])
    pts=xyz[faces]
    gap=np.linalg.norm(pts[:,[0,1,2]]-pts[:,[1,2,0]],axis=2)
    return faces[(gap<=max_edge).all(axis=1)]


def eligible_pair(view, other, min_center_m=MIN_NEIGHBOR_M):
    return (view.epoch == other.epoch and abs(other.tick-view.tick) >= 600_000_000
            and min_center_m <= np.linalg.norm(other.center-view.center) <= MAX_NEIGHBOR_M)


def witness_pair_support(world, witnesses):
    """Two supporting cameras must also be separated from each other."""
    supported = np.zeros(len(world), dtype=bool)
    for (a, valid_a), (b, valid_b) in combinations(witnesses, 2):
        if not eligible_pair(a,b,min_center_m=MIN_PARALLAX_M):
            continue
        pair = np.flatnonzero(valid_a & valid_b & ~supported)
        shift = b.center-a.center
        # Remove the component along the first witness's ray; moving straight
        # toward the same point cannot make duplicate evidence independent.
        dirs=world[pair]-a.center
        d2=np.einsum('ij,ij->i',dirs,dirs)
        transverse_sq=float(shift@shift)-(dirs@shift)**2/np.maximum(d2,1e-12)
        supported[pair]=(d2>1e-12)&(transverse_sq>=MIN_PARALLAX_M**2)
    return supported


def merge_surfaces(points, rgb, points_support, faces):
    """Voxel-average measured points and reindex only pre-approved image faces."""
    if not len(points):
        return dict(xyz=np.empty((0,3),dtype=np.float32), rgb=np.empty((0,3),dtype=np.uint8),
                    faces=np.empty((0,3),dtype=np.int32), support=np.empty(0,dtype=np.uint16))
    keys=np.floor(points/VOXEL_M).astype(np.int64)
    _,inv=np.unique(keys,axis=0,return_inverse=True)
    n=np.bincount(inv)
    voxel_xyz=np.column_stack([np.bincount(inv,weights=points[:,i])/n for i in range(3)])
    voxel_rgb=np.rint(np.column_stack([np.bincount(inv,weights=rgb[:,i])/n for i in range(3)])).astype(np.uint8)
    voxel_support=np.zeros(len(n),dtype=np.uint16)
    np.maximum.at(voxel_support,inv,points_support)
    mesh=inv[faces]
    mesh=mesh[(mesh[:,0]!=mesh[:,1])&(mesh[:,1]!=mesh[:,2])&(mesh[:,0]!=mesh[:,2])]
    _,unique_idx=np.unique(np.sort(mesh,axis=1),axis=0,return_index=True)
    mesh=mesh[np.sort(unique_idx)].astype(np.int32)
    return dict(xyz=voxel_xyz.astype(np.float32),rgb=voxel_rgb,faces=mesh,support=voxel_support)


def attach_recovered_points(strict, strict_points, extra_points, extra_rgb):
    """Fill only new measured voxels. Never move or recolor the strict map."""
    if len(extra_points)==0:
        return strict,0
    pts=np.concatenate([strict_points,extra_points])
    _,inv=np.unique(np.floor(pts/VOXEL_M).astype(np.int64),axis=0,return_inverse=True)
    occupied=np.zeros(inv.max()+1,dtype=bool)
    occupied[inv[:len(strict_points)]]=True
    include=~occupied[inv[len(strict_points):]]
    extra=merge_surfaces(extra_points[include],extra_rgb[include],
                         np.full(include.sum(),MIN_SUPPORTS,dtype=np.uint16),
                         np.empty((0,3),dtype=np.int32))
    combined={k:np.concatenate([strict[k],extra[k]]) for k in ('xyz','rgb','support')}
    combined['faces']=strict['faces']
    return combined,len(extra['xyz'])


def map_from_views(frames, baseline, consensus, counts, *, ray_parallax=False):
    chunks, colors, faces, views_per_point=[],[],[],[]
    extra_points,extra_rgb=[],[]
    offset,recovered=0,0
    for view in frames:
        v,u=np.mgrid[0:view.depth.shape[0]:PATCH_STEP_PX,0:view.depth.shape[1]:PATCH_STEP_PX]
        z=view.depth[v,u]
        good=z>0
        u0,v0=u[good],v[good]
        xyz=view.rotation.apply(cloud_xyz(z[good],u0,v0,view.k))+view.center
        if not len(xyz):
            continue
        support=np.zeros(len(xyz),dtype=np.uint16)
        if consensus:
            witnesses=[]
            for other in frames:
                primary=eligible_pair(view,other)
                if not (primary or ray_parallax and eligible_pair(view,other,min_center_m=MIN_PARALLAX_M)):
                    continue
                agreement=view_support(xyz,u0,v0,view,other,view.k[0]*baseline)
                if primary:
                    support+=agreement
                if ray_parallax and agreement.any():
                    witnesses.append((other,agreement))
            if ray_parallax and len(witnesses)>=2:
                this_recovered=(support<MIN_SUPPORTS)&witness_pair_support(xyz,witnesses)
                recovered+=int(this_recovered.sum())
                extra_points.append(xyz[this_recovered])
                extra_rgb.append(view.rgb[v0[this_recovered],u0[this_recovered]])
        accepted=(support>=MIN_SUPPORTS) if consensus else np.ones(len(xyz),dtype=bool)
        grid=np.full(good.shape,-1,dtype=np.int32)
        line=np.flatnonzero(good.ravel())[accepted]
        grid.ravel()[line]=np.arange(len(line),dtype=np.int32)
        a=xyz[accepted]
        if consensus:
            faces.append(patch_faces(grid,a)+offset)
        chunks.append(a)
        colors.append(view.rgb[v0[accepted],u0[accepted]])
        views_per_point.append(support[accepted])
        offset+=len(a)
    if offset==0:
        raise RuntimeError('no supported stereo surface output')
    strict_points=np.concatenate(chunks)
    result=merge_surfaces(strict_points,np.concatenate(colors),np.concatenate(views_per_point),
                          np.concatenate(faces) if faces else np.empty((0,3),dtype=np.int32))
    if ray_parallax:
        counts['extra_samples']=recovered
        counts['extra_vertices']=0
        if recovered:
            result,counts['extra_vertices']=attach_recovered_points(
                result,strict_points,np.concatenate(extra_points),np.concatenate(extra_rgb))
    counts.update(samples=offset,vertices=len(result['xyz']),triangles=len(result['faces']))
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source_run',type=Path)
    ap.add_argument('output',type=Path)
    ap.add_argument('--compare-ray-parallax',action='store_true',
                    help='also export an offline point candidate using per-ray transverse view separation')
    ap.add_argument('--dense-keyframes',action='store_true',
                    help='offline diagnostic: use 150 ms, 2 cm or 1 degree for stereo frame selection')
    ap.add_argument('--max-depth-m',type=float,default=DEPTH_RANGE_M[1],
                    help='optional nearer optical depth cap for the complete offline comparison')
    ap.add_argument('--orientation-gate',action='store_true',
                    help='optional directional texture gate for this offline surface reconstruction')
    args=ap.parse_args()
    if not DEPTH_RANGE_M[0] < args.max_depth_m <= DEPTH_RANGE_M[1]:
        ap.error('maximum depth must be within the offline stereo depth range')
    source,out=args.source_run.resolve(),args.output.resolve()
    (raw,)=(source/'raw').glob('*.db3')
    out.mkdir(parents=True,exist_ok=False)
    cv2.setNumThreads(2)
    start=perf_counter()
    counts=Counter()
    orientation_min=STEREO_ORIENTATION_GATE_MIN if args.orientation_gate else 0.
    with sqlite3.connect(f'{raw.as_uri()}?mode=ro',uri=True) as db:
        poses=read_poses(db)
        frames,baseline=read_views(db,poses,source/'config_snapshot/robot.scn',counts,
                                   dense=args.dense_keyframes,orientation_min=orientation_min)
    if len(frames)<3:
        raise RuntimeError('fewer than three time- and pose-validated stereo views')
    if args.max_depth_m<DEPTH_RANGE_M[1]:
        for view in frames:
            view.depth[view.depth>args.max_depth_m]=0.
    anchor=min(poses)
    timing={'reads_and_stereo_s':perf_counter()-start}
    summary={'source_run':str(source),'feedback_source':'svin2','truth_role':'not read by this program',
             'source_topics':[ODOM_TOPIC,STATUS_TOPIC,*[f'{INPUT}/{side}/{name}' for side in ('left','right') for name in ('camera_info','image_color')]],
             'map_frame':ODOM,'anchor_tick_ns':anchor,'baseline_m':baseline,'views':len(frames),
             'pose_extent_xyz_m':np.ptp(np.stack([v.center for v in frames]),axis=0).tolist(),
             'counts':dict(counts),'profiles':{},'timing':timing,
             'parameters':dict(depth_range_m=(DEPTH_RANGE_M[0],args.max_depth_m),voxel_m=VOXEL_M,view_support=MIN_SUPPORTS,
                               lr_max_diff_px=WITHIN_EYE_MAX_DIFF_PX,min_neighbor_m=MIN_NEIGHBOR_M,
                               lateral_min_neighbor_m=MIN_PARALLAX_M,patch_step_px=PATCH_STEP_PX,
                               dense_keyframes=args.dense_keyframes,orientation_min=orientation_min)}
    profiles=[('stereo_only',False,False),('stereo_surface',True,False)]
    if args.compare_ray_parallax:
        profiles.append(('stereo_surface_ray_parallax',True,True))
        summary['parameters']['extra_witness_profile']='2 other views, mutually time-separated and transverse; no extra mesh or free-space votes'
    for profile,consensus,adaptive in profiles:
        t0=perf_counter()
        count={}
        data=map_from_views(frames,baseline,consensus,count,ray_parallax=adaptive)
        np.savez_compressed(out/f'{profile}.npz',**data,anchor_tick_ns=anchor,frame=ODOM)
        summary['profiles'][profile]=count
        timing[f'{profile}_s']=perf_counter()-t0
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
