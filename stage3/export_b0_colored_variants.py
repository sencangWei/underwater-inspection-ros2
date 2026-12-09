"""Compare native B0 RGB exports and fixed offline SOR from one finished database."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager
import numpy as np
from scipy.spatial import cKDTree


RUNTIME = Path(__file__).resolve().parents[1]/'.local/stage3-humble/root'
EXPORTS = (('uncut', 0), ('depth_5m', 5), ('depth_4m', 4))
SOR_K = 24
SOR_SIGMA = 1.


def read_cloud(path):
    """Read native ASCII PLY vertices and their original RGB, not the camera tail."""
    fields = []
    count = 0
    with path.open() as file:
        if file.readline().strip() != 'ply' or file.readline().strip() != 'format ascii 1.0':
            raise ValueError('expected native ASCII PLY output')
        current = None
        for line in file:
            row = line.split()
            if not row:
                continue
            if row == ['end_header']:
                break
            if row[0] == 'element':
                current = row[1]
                if current == 'vertex':
                    count = int(row[2])
            if row[0] == 'property' and current == 'vertex':
                fields.append(row[-1])
        if count <= 0:
            raise ValueError('native export contains no cloud vertices')
        columns = [fields.index(k) for k in ('x','y','z','red','green','blue')]
        data = np.loadtxt(file,usecols=columns,max_rows=count,ndmin=2)
    if data.shape != (count,6) or not np.isfinite(data).all() or np.any((data[:,3:] < 0)|(data[:,3:] > 255)):
        raise ValueError('incomplete or invalid XYZRGB vertices')
    return data


def sor_mask(xyz,k=SOR_K,sigma=SOR_SIGMA):
    """PCL-style SOR, using mean distance to k other points and sample stddev."""
    if not 1 <= k < len(xyz) or not np.isfinite(sigma) or sigma <= 0:
        raise ValueError('SOR needs more points than neighbors and a positive finite sigma')
    dist = cKDTree(xyz).query(xyz,k=k+1,workers=2)[0][:,1:].mean(axis=1)
    mean,std = float(dist.mean()),float(dist.std(ddof=1))
    limit = mean+sigma*std
    return dist<=limit, dict(neighbors=k,stddev_multiplier=sigma,mean_neighbor_distance_m=mean,
                             sample_stddev_m=std,threshold_m=limit)


def write_cloud(path,cloud):
    with path.open('x') as f:
        f.write(f'ply\nformat ascii 1.0\nelement vertex {len(cloud)}\n'
                'property float x\nproperty float y\nproperty float z\n'
                'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
        np.savetxt(f,cloud,fmt='%.9g %.9g %.9g %d %d %d')


def render(path,clouds,trajectory,detail=False):
    font_path = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    cn = font_path.is_file()
    font = font_manager.FontProperties(fname=str(font_path)) if cn else font_manager.FontProperties()
    window = [clouds['depth_5m']] if detail else clouds.values()
    xyz = np.concatenate([cloud[:,:3] for cloud in window]+[trajectory])
    lo,hi = xyz.min(axis=0),xyz.max(axis=0)
    spans = np.maximum(hi-lo,.2)
    lo,hi = lo-.04*spans,hi+.04*spans
    fig,axes = plt.subplots(2,2,figsize=(12,10),subplot_kw={'projection':'3d'})
    fig.subplots_adjust(left=.03,right=.95,bottom=.085,top=.9,hspace=.06)
    names = (('不限距离','No depth cutoff'),('深度 ≤ 5 米','Depth ≤ 5 m'),
             ('深度 ≤ 4 米','Depth ≤ 4 m'),('深度 ≤ 4 米 + SOR','Depth ≤ 4 m + SOR'))
    for ax,(a,labels) in zip(axes.flat,zip(clouds.values(),names)):
        visible = a[((a[:,:3]>=lo)&(a[:,:3]<=hi)).all(axis=1)]
        ax.scatter(*visible[:,:3].T,s=1.5,c=visible[:,3:]/255,alpha=.72,edgecolors='none',depthshade=False)
        ax.plot(*trajectory.T,color='#cb6235',lw=1.7)
        ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),zlim=(lo[2],hi[2]))
        ax.set_box_aspect(spans)
        ax.view_init(23,-68)
        ax.set_xlabel('X / m')
        ax.set_ylabel('Y / m')
        ax.set_zlabel('Z / m')
        ax.tick_params(labelsize=7)
        count = f'{len(visible):,}/{len(a):,}' if len(visible) != len(a) else f'{len(a):,}'
        ax.set_title(f'{labels[0 if cn else 1]} · {count}',fontproperties=font,fontsize=12)
    title = ('B0 · 彩色点云对照 · 近场' if cn else 'B0 · RGB export comparison · near field') if detail else (
        'B0 · 彩色点云对照 · 全范围' if cn else 'B0 · RGB export comparison · full extent')
    fig.suptitle(title,
                 fontproperties=font,fontsize=17,y=.97)
    note = ('统一近场范围来自 5 米点云与轨迹 · 分数为图中点数 / 导出总数 · 橙线为估计轨迹' if cn else
            'Shared near-field crop from 5 m cloud and trajectory · Counts: visible / exported · Orange: estimated path') if detail else (
            '同一视角与坐标范围 · 橙线是估计关键帧轨迹 · 未补面，未验证规划' if cn else
            'Same camera and bounds · Orange: estimated trajectory · No mesh or planning validation')
    fig.text(.5,.041,note,
             ha='center',fontproperties=font,fontsize=10,color='#526575')
    fig.savefig(path,dpi=160)
    plt.close(fig)


def digest(path):
    h = sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):
            h.update(chunk)
    return h.hexdigest()


def run(db,out,runtime):
    ros = runtime/'opt/ros/humble'
    binary = ros/'bin/rtabmap-export'
    if not db.is_file() or not binary.is_file():
        raise ValueError('finished RTAB database and archived rtabmap-export are required')
    if db.with_name(db.name+'-wal').exists():
        raise ValueError('close the RTAB replay before copying its database')
    out.mkdir(parents=True)
    source_hash = digest(db)
    env = dict(os.environ)
    libs = (ros/'lib',ros/'lib/x86_64-linux-gnu',runtime/'usr/lib/x86_64-linux-gnu')
    env['LD_LIBRARY_PATH'] = ':'.join([*map(str,libs),env.get('LD_LIBRARY_PATH','')]).rstrip(':')
    clouds, commands = {}, {}
    original_pose = None
    with TemporaryDirectory(prefix='b0-rgb-export-') as tmp:
        copy = Path(tmp)/'source.db'
        shutil.copy2(db,copy)
        if digest(copy)!=source_hash:
            raise ValueError('source DB changed while being copied')
        for name,limit in EXPORTS:
            cmd = [str(binary),'--cloud','--poses','--opt','2','--ascii',
                   '--decimation','4','--voxel','0.03','--threads','2','--max_range',str(limit),
                   '--output',name,'--output_dir',str(out),str(copy)]
            commands[name] = cmd
            log = out/f'{name}.log'
            with log.open('x') as f:
                f.write(shlex.join(cmd)+'\n')
                f.flush()
                subprocess.run(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
            if 'optimized poses loaded' not in log.read_text():
                raise ValueError('native exporter did not report the saved optimized poses')
            pose = (out/f'{name}_poses.txt').read_bytes()
            if original_pose is not None and pose!=original_pose:
                raise ValueError('replay poses differ between point-cloud exports')
            original_pose = pose
            clouds[name] = read_cloud(out/f'{name}_cloud.ply')
    mask,sor = sor_mask(clouds['depth_4m'][:,:3])
    clouds['depth_4m_sor'] = clouds['depth_4m'][mask]
    sor.update(input_points=len(mask),retained_points=int(mask.sum()),removed_points=int((~mask).sum()))
    write_cloud(out/'depth_4m_sor_cloud.ply',clouds['depth_4m_sor'])
    if digest(db)!=source_hash:
        raise ValueError('source database changed during export')
    trajectory = np.loadtxt(out/'uncut_poses.txt',usecols=(1,2,3),ndmin=2)
    render(out/'b0_colored_variants.png',clouds,trajectory)
    render(out/'b0_colored_variants_detail.png',clouds,trajectory,detail=True)
    files = {name:dict(ply=f'{name}_cloud.ply',
                       poses=f'{"depth_4m" if name == "depth_4m_sor" else name}_poses.txt')
             for name in clouds}
    summary = dict(database=str(db),database_sha256=source_hash,source_db_unchanged=True,commands=commands,
                   camera_depth_limits_m=dict(EXPORTS),voxel_size_m=.03,decimation=4,
                   keyframes=len(trajectory),estimated_trajectory_extent_xyz_m=np.ptp(trajectory,axis=0).tolist(),
                   estimated_path_length_m=float(np.linalg.norm(np.diff(trajectory,axis=0),axis=1).sum()),
                   point_counts={name:len(a) for name,a in clouds.items()},sor=sor,files=files,
                   plots=dict(full='b0_colored_variants.png',detail='b0_colored_variants_detail.png'),
                   parameters_note='0 disables native per-frame optical depth cutoff; SOR is display-only',
                   source_scope='native RGB cloud export from stored estimates, no occupancy updates or control',
                   sor_reference='https://pointclouds.org/documentation/tutorials/statistical_outlier.html')
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('database',type=Path)
    cli.add_argument('output',type=Path)
    cli.add_argument('--runtime',type=Path,default=RUNTIME)
    a = cli.parse_args()
    db,out,runtime = (p.resolve() for p in (a.database,a.output,a.runtime))
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        cli.error('choose a new evidence directory')
    try:
        run(db,out,runtime)
    except Exception:
        if out.is_dir():
            out.rename(failed)
        raise
