"""Same-pixel and same-keyframe B0 ablation of display thresholds."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import argparse
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
import sqlite3

import cv2
import numpy as np

from audit_pillar_optical_depth import audit_regions
from audit_rear_pillar_coverage import read_snapshots, sectors
from extract_coherent_stereo_patches import coherent_patch_cloud
from local_mapping_odom import FLIP
from reconstruct_stereo_surface import (
    DEPTH_RANGE_M, left_right_gate, map_from_views, read_poses, read_views, x_texture,
)
from score_surface_reconstruction import observable, score, surface_targets, truth_at, truth_poses
from stereo_rig import read_stereo_rig


def stages(left,right,fb,matcher,orientation_min=0.):
    gl,gr=(cv2.cvtColor(m,cv2.COLOR_RGB2GRAY) for m in (left,right))
    dl=matcher.compute(gl,gr).astype(np.float32)/16.
    dr=matcher.compute(cv2.flip(gr,1),cv2.flip(gl,1)).astype(np.float32)[:,::-1]/16.
    z=np.divide(fb,dl,out=np.zeros_like(dl),where=dl>0)
    ranged=(z>=DEPTH_RANGE_M[0])&(z<=DEPTH_RANGE_M[1])
    full=np.ones(z.shape,dtype=bool)
    lr=left_right_gate(dl,dr,full,full)
    strict=ranged&left_right_gate(dl,dr,x_texture(gl,orientation_min),x_texture(gr,orientation_min))
    return np.where(ranged,z,0.),np.where(ranged&lr,z,0.),np.where(strict,z,0.)


def frame_evidence(frame, depths, physical_cam, rotation, target):
    fx,fy,cx,cy=frame.k
    v,u=np.mgrid[0:frame.depth.shape[0]:5,0:frame.depth.shape[1]:5]
    ray=rotation.apply(np.stack(((u-cx)/fx,(v-cy)/fy,np.ones_like(u)),axis=-1).reshape(-1,3))
    center,(radius,lo,hi),*_=target
    expected,regions=audit_regions(ray,physical_cam,center,radius,(lo,hi))
    results={}
    for region,mask in regions.items():
        stages={}
        for name,depth in zip(('raw_sgbm','lr_checked','lr_and_texture'),depths):
            got=depth[v,u].ravel()
            present=mask&(got>0)&(got<=4.)
            accurate=present&(abs(got-expected)<=.15)
            stages[name]=dict(valid=int(present.sum()), within_15cm=int(accurate.sum()),outside_15cm=int((present&~accurate).sum()))
        results[region]=dict(pixels=int(mask.sum()),stages=stages)
    return results


def plot_clouds(path, clouds):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import font_manager, pyplot as plt
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),'axes.unicode_minus':False})
    fig,axes=plt.subplots(1,3,figsize=(16,5.6),subplot_kw=dict(projection='3d',proj_type='ortho'),layout='constrained',facecolor='#edf4f6')
    fig.suptitle('同一趟原始双目 · 只改变点云筛查',fontsize=18)
    bounds=((1.,5.7),(-1.9,3.0),(-4.45,-.72))
    for ax,(label,c) in zip(axes,clouds):
        xyz=c['xyz']; ax.scatter(*xyz.T,c=c['rgb']/255,s=4,alpha=.87,depthshade=False,linewidths=0)
        ax.set(xlim=bounds[0],ylim=bounds[1],zlim=bounds[2],xlabel='前向 / 米',ylabel='左向 / 米',zlabel='局部 Z / 米')
        ax.set_box_aspect([b-a for a,b in bounds])
        ax.view_init(elev=20,azim=-126)
        ax.set_title(f'{label} · {len(xyz):,} 点')
    fig.savefig(path,dpi=150)
    plt.close(fig)


def run(source,out):
    (db,)=(source/'raw').glob('*.db3')
    scene=source/'config_snapshot'
    out.mkdir(parents=True,exist_ok=False)
    cv2.setNumThreads(2)
    raw_and_lr=[]
    def capture_depth(left,right,fb,matcher,*,orientation_min):
        raw,lr,strict=stages(left,right,fb,matcher,orientation_min)
        raw_and_lr.append((raw,lr))
        return strict,int(np.count_nonzero(raw)),int(np.count_nonzero(strict))
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as sql:
        poses=read_poses(sql)
        frames,base=read_views(sql,poses,scene/'robot.scn',Counter(),depth_estimator=capture_depth)
    anchor=min(poses)
    rt=truth_poses(db)
    mount=read_stereo_rig(scene/'robot.scn')[0]['left']
    target=surface_targets(scene/'world.scn')['pillar_main']
    diagnostics=[]
    for idx in np.unique(np.linspace(0,len(frames)-1,15,dtype=int)):
        f=frames[idx]
        try:
            r,p=truth_at(rt,f.tick)
        except ValueError:
            continue
        info=frame_evidence(f,(*raw_and_lr[idx],f.depth),p+r.apply(mount.position),r*mount.rotation,target)
        diagnostics.append(dict(source_ns=f.tick,**info))
    candidates=[
        ('baseline_4m','当前门槛 · 4 米',[replace(f,depth=np.where(f.depth<=4.,f.depth,0.)) for f in frames]),
        ('no_texture_4m','不设纹理硬门 · 4 米',[replace(f,depth=np.where(lr<=4.,lr,0.)) for f,(_,lr) in zip(frames,raw_and_lr)]),
        ('baseline_7m','当前门槛 · 7 米',frames),
    ]
    ref_rot,ref_center=truth_at(rt,anchor)
    est_p,est_r,_=poses[anchor]
    world=lambda pts:(ref_rot*FLIP.inv()*est_r.inv()).apply(pts-est_p)+ref_center
    snapshots,*_=read_snapshots(db,scene/'robot.scn',rt,{t for t in poses})
    visible=observable(target[2],target[3],snapshots)
    rear=visible&(sectors(target[3][:,:2])==0)
    results,images={},[]
    for profile,label,fs in candidates:
        counts={}
        output=map_from_views(fs,base,True,counts)
        payload={**output,'anchor_tick_ns':anchor,'frame':'stage3_odom'}
        np.savez_compressed(out/f'{profile}.npz',**payload)
        patches,_=coherent_patch_cloud(payload)
        result=score(world(output['xyz']),target,visible)
        result['rear_visible_points_supported']=score(world(output['xyz']),target,rear)['supported_visible_patches']
        result['rear_visible_connected_supported']=score(world(patches['xyz']),target,rear)['supported_visible_patches']
        result['vertices']=len(output['xyz'])
        result['coherent_vertices']=len(patches['xyz'])
        results[profile]=result
        images.append((label,output))
    plot_clouds(out/'ablation-3d.png',images)
    report=dict(scope='same image keyframes, same original estimated pose, truth only for evaluation',
                keyframes=len(frames),diagnostic_sample_frames=diagnostics, maps=results)
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    run(a.source.resolve(),a.output.resolve())
