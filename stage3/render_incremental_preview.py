"""Show real prefix maps through source-clock time. No manufactured frames/geometry."""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


def preview(run, speed):
    meta=json.loads((run/'incremental.json').read_text())
    timeline=meta['snapshots']
    font=font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    bold=font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
    with np.load(run/timeline[-1]['file']) as end:
        bounds=np.concatenate((end['xyz'],end['path_xyz']))
    lo,hi=np.floor(np.min(bounds,axis=0)-.1),np.ceil(np.max(bounds,axis=0)+.1)
    bounds_z=(lo[2],hi[2])
    # Fixed axes preserve scale across the clip; the final bounds set only
    # the drawing viewport, never any earlier map's contents.
    with tempfile.TemporaryDirectory(prefix='stage3-surface-preview-') as temp:
        scratch=Path(temp)
        durations=[]
        for i,snapshot in enumerate(timeline):
            with np.load(run/snapshot['file']) as data:
                points,faces,path=data['xyz'],data['faces'],data['path_xyz']
            fig=plt.figure(figsize=(12,6.5),dpi=100,layout='constrained',facecolor='#f3f7fa')
            fig.suptitle('B0 三维表面按采样顺序累积',fontproperties=bold,fontsize=22)
            ax,top=fig.add_subplot(121,projection='3d',proj_type='ortho'),fig.add_subplot(122)
            ax.set_title('三维斜视 · 只画已复核的测量',fontproperties=font,pad=8)
            top.set_title('同一时刻俯视 · 橙线为相机路径',fontproperties=font,pad=8)
            if len(points):
                ax.scatter(*points.T,color='#446b83',s=3,alpha=.57,depthshade=False,linewidths=0)
                top.scatter(points[:,0],points[:,1],color='#306a8d',s=4,alpha=.63,linewidths=0)
                if len(faces):
                    tris=points[faces]
                    normals=np.cross(tris[:,1]-tris[:,0],tris[:,2]-tris[:,0])
                    normals/=np.maximum(np.linalg.norm(normals,axis=1),1e-8)[:,None]
                    shade=.61+.39*np.abs(normals @ np.array((.51,.62,.59)))
                    ax.add_collection3d(Poly3DCollection(tris,facecolor=np.outer(shade,(.26,.64,.76)),
                                                        edgecolor='none',alpha=.91))
            else:
                ax.text2D(.16,.52,'等待不同位置的观测取得一致支持',transform=ax.transAxes,fontproperties=font,fontsize=11)
            ax.plot(*path.T,color='#cd732a',alpha=.8,linewidth=1.4)
            top.plot(path[:,0],path[:,1],color='#cd732a',linewidth=1.5)
            top.scatter(path[-1:,0],path[-1:,1],color='#e48c3e',edgecolor='white',s=60,zorder=5)
            top.set_xlim(lo[0],hi[0])
            top.set_ylim(lo[1],hi[1])
            top.set_aspect('equal')
            top.grid(alpha=.17)
            ax.set_xlim(lo[0],hi[0])
            ax.set_ylim(lo[1],hi[1])
            ax.set_zlim(*bounds_z)
            ax.set_box_aspect(hi-lo)
            ax.view_init(23,37)
            for a in (ax,top):
                a.set_xlabel('局部 X（米）',fontproperties=font)
                a.set_ylabel('局部 Y（米）',fontproperties=font)
            ax.set_zlabel('局部 Z（米）',fontproperties=font)
            top.text(.02,.98,f'采样时间 {snapshot["seconds"]:.1f} 秒\n{len(points):,} 个顶点 · {len(faces):,} 个面片',
                     transform=top.transAxes,ha='left',va='top',fontproperties=font,fontsize=11,
                     bbox={'facecolor':'white','edgecolor':'#c2d3dd','alpha':.93,'pad':5})
            fig.text(.5,.014,f'录包回放 · 约 {speed:g} 倍速 · 未用真值 · 未观测处留空',
                     fontproperties=font,fontsize=9,ha='center',color='#516b7b')
            # Constrained layout keeps the labels readable even at the first blank snapshot.
            image=scratch/f'{i:03d}.png'
            fig.savefig(image,facecolor=fig.get_facecolor())
            plt.close(fig)
            duration=max(.12,(timeline[i+1]['seconds']-snapshot['seconds'])/speed) if i+1<len(timeline) else 1.6
            durations.append((image,duration))
        preview=run/'growth-final.png'
        shutil.copyfile(durations[-1][0],preview)
        sequence=scratch/'sequence.txt'
        sequence.write_text(''.join(f"file '{p.name}'\nduration {dt:.5f}\n" for p,dt in durations)
                            +f"file '{durations[-1][0].name}'\n")
        base=['ffmpeg','-v','error','-nostdin','-n','-f','concat','-safe','1','-i',str(sequence)]
        subprocess.run([*base,'-an','-vf','fps=12,format=yuv420p','-c:v','libx264','-crf','20',
                        '-movflags','+faststart',str(run/'surface-growth.mp4')],check=True)
        subprocess.run([*base,'-an','-vf','fps=8,scale=900:-2','-c:v','libwebp_anim','-loop','0','-q:v','77',
                        str(run/'surface-growth.webp')],check=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    ap.add_argument('--time-compression',type=float,default=4.)
    args=ap.parse_args()
    if not np.isfinite(args.time_compression) or args.time_compression<=0:
        ap.error('time-compression must be positive')
    preview(args.run.resolve(),args.time_compression)


if __name__=='__main__':
    main()
