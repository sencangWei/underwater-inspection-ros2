"""Show original observed camera pixels beside the latest causal map snapshot."""

import argparse
import base64
import json
from pathlib import Path
import sqlite3
import subprocess

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from PIL import Image as Canvas, ImageDraw, ImageFont
from sensor_msgs.msg import Image

from local_mapping_odom import source_ns
from reconstruct_stereo_surface import rgb_decode, rows


FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLD = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
TOPIC = '/bluerov2/stereo/left/image_color'
W, H = 1200, 660
VIDEO_HZ = 10


def map_panel(file, lo, hi):
    with np.load(file) as s:
        xyz, faces, path = s['xyz'], s['faces'], s['path_xyz']
    fig = plt.figure(figsize=(5.7, 4.5), dpi=100, facecolor='#f2f7fa')
    ax = fig.add_axes([.07, .04, .88, .93], projection='3d', proj_type='ortho', facecolor='#f2f7fa')
    ax.plot(*path.T, color='#c77233', linewidth=1.7, zorder=1)
    if len(xyz):
        ax.scatter(*xyz.T, color='#376b85', s=3.5, alpha=.65, linewidths=0,depthshade=False)
        if len(faces):
            tri = xyz[faces]
            normal = np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            normal /= np.maximum(np.linalg.norm(normal,axis=1),1e-8)[:,None]
            light = .55+.45*np.abs(normal @ np.array((.51,.62,.59)))
            ax.add_collection3d(Poly3DCollection(tri,facecolor=np.outer(light,(.34,.70,.79)),
                                                  edgecolor='none',alpha=.92))
    else:
        ax.text2D(.22,.53,'等待不同位置的观测互相确认',transform=ax.transAxes,
                  fontproperties=FontProperties(fname=FONT),fontsize=11)
    ax.set_xlim(lo[0],hi[0])
    ax.set_ylim(lo[1],hi[1])
    ax.set_zlim(lo[2],hi[2])
    ax.set_box_aspect(hi-lo)
    ax.view_init(23,39)
    ax.tick_params(labelsize=8)
    fig.canvas.draw()
    ret=Canvas.fromarray(np.asarray(fig.canvas.buffer_rgba())[:,:,:3].copy())
    plt.close(fig)
    return ret


def compose(raw, panel, frame_tick, display_tick, snapshot, zero):
    title=ImageFont.truetype(BOLD,27)
    text=ImageFont.truetype(FONT,18)
    small=ImageFont.truetype(FONT,15)
    bg=Canvas.new('RGB',(W,H),'#edf3f7')
    draw=ImageDraw.Draw(bg)
    draw.rectangle((0,0,W,83),fill='#122d40')
    sec=(display_tick-zero)/1e9
    draw.text((24,11),'B0 同步回放 · 相机画面与三维地图',font=title,fill='white')
    draw.text((25,49),f'源时间 {sec:05.1f} 秒  |  1 倍速录包回放  |  非现场实时处理',font=text,fill='#c9e0ec')
    draw.text((25,98),'原始左目画面',font=text,fill='#122d40')
    draw.text((615,98),'当时能够建出的三维表面',font=text,fill='#122d40')
    pic=Canvas.fromarray(raw).resize((566,424),Canvas.BILINEAR)
    bg.paste(pic,(24,132))
    bg.paste(panel,(607,123))
    draw.text((24,575),f'相机时间 {(frame_tick-zero)/1e9:.1f} 秒',font=small,fill='#24495e')
    draw.text((615,575),f'地图快照 {snapshot["seconds"]:.1f} 秒 · {snapshot["triangles"]:,} 面片',
              font=small,fill='#24495e')
    draw.line((24,607,1176,607),fill='#bfcfda',width=1)
    draw.text((24,623),'右侧保留该时刻可用的最近快照，没有用后续帧补图。橙线是记录的相机路径。',
              font=small,fill='#415b6a')
    return bg


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path)
    args=ap.parse_args()
    run=args.run.resolve()
    meta=json.loads((run/'incremental.json').read_text())
    timeline=meta['snapshots']
    zero, end=timeline[0]['tick_ns'],timeline[-1]['tick_ns']
    target=timeline[-3]['tick_ns']
    raw_db,=(Path(meta['source_run'])/'raw').glob('*.db3')
    names=['camera-map-sync.mp4','camera-map-sync.html','camera-map-sync.png','camera-map-sync.json']
    if any((run/n).exists() for n in names):
        ap.error('a synchronized preview exists, use a fresh run copy')
    with np.load(run/timeline[-1]['file']) as f:
        bound=np.concatenate((f['xyz'],f['path_xyz']))
    lo,hi=np.floor(bound.min(0)-.1),np.ceil(bound.max(0)+.1)
    panels=[map_panel(run/s['file'],lo,hi) for s in timeline]
    video=run/names[0]
    ffmpeg=['ffmpeg','-v','error','-nostdin','-n','-f','rawvideo','-pix_fmt','rgb24','-video_size',f'{W}x{H}',
            '-r',str(VIDEO_HZ),'-i','-','-an','-threads','2','-vcodec','libx264','-preset','veryfast',
            '-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(video)]
    used=[]
    still=False
    with sqlite3.connect(f'{raw_db.as_uri()}?mode=ro',uri=True) as db, subprocess.Popen(ffmpeg,stdin=subprocess.PIPE) as process:
        frames=((source_ns(m.header.stamp),m) for m in rows(db,TOPIC,Image))
        upcoming=next(frames,None)
        last=None
        j=0
        for t in range(zero,end+1,1_000_000_000//VIDEO_HZ):
            while upcoming is not None and upcoming[0]<=t:
                last=(upcoming[0],rgb_decode(upcoming[1]))
                upcoming=next(frames,None)
                if last[0]==target:
                    i=next(i for i,s in enumerate(timeline) if s['tick_ns']==target)
                    compose(last[1],panels[i],target,target,timeline[i],zero).save(run/names[2])
                    still=True
            if last is None:
                raise ValueError('no original camera frame for earliest map timestamp')
            while j+1<len(timeline) and timeline[j+1]['tick_ns']<=t:
                j+=1
            assert timeline[j]['tick_ns']<=t and last[0]<=t
            process.stdin.write(compose(last[1],panels[j],last[0],t,timeline[j],zero).tobytes())
            used.append((t,last[0],timeline[j]['tick_ns']))
        process.stdin.close()
        if process.wait()!=0:
            raise RuntimeError('ffmpeg preview export failed')
    if not still:
        raise ValueError('no exact raw left-eye frame for still')
    html='''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>B0 同步回放</title>
<body style="margin:0;background:#142f42"><video controls playsinline preload="metadata"
style="display:block;width:min(1200px,100vw);max-height:100dvh;margin:auto" src="data:video/mp4;base64,VIDEO"></video></body></html>'''
    (run/names[1]).write_text(html.replace('VIDEO',base64.b64encode(video.read_bytes()).decode()))
    result=dict(source_run=meta['source_run'],camera_topic=TOPIC,viewer_rate_hz=VIDEO_HZ,encoded_frames=len(used),
                matched_still_source_ns=target,pose_role='no truth input',future_map_snapshots=0,
                max_camera_age_ms=max((t-v)/1e6 for t,v,_ in used),
                max_displayed_snapshot_age_s=max((t-s)/1e9 for t,_,s in used),
                map_snapshot_policy='hold latest generated patch map until next snapshot; acquisition time only',
                timing_trace=[[t,v,s] for t,v,s in used])
    (run/names[3]).write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='timing_trace'},indent=2))


if __name__=='__main__':
    main()
