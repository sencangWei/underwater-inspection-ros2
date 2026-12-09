"""Render measured-only surface patches and the independent sonar projection."""

import argparse
import base64
import gzip
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np


def load(path):
    with np.load(path) as f:
        return {k:f[k] for k in f.files}


def export_ply(path, optical):
    header = (
        'ply\nformat ascii 1.0\ncomment Measured surface patches only. No infilled scene geometry.\n'
        f'element vertex {len(optical["xyz"])}\nproperty float x\nproperty float y\nproperty float z\n'
        'property uchar red\nproperty uchar green\nproperty uchar blue\n'
        f'element face {len(optical["faces"])}\nproperty list uchar int vertex_indices\nend_header\n'
    )
    with path.open('x') as f:
        f.write(header)
        np.savetxt(f,np.column_stack((optical['xyz'],optical['rgb'])),fmt='%.5f %.5f %.5f %d %d %d')
        np.savetxt(f,np.column_stack((np.full(len(optical['faces']),3),optical['faces'])),fmt='%d')


def png(path, optical, sound, all_stereo):
    regular = font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    bold = font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
    fig=plt.figure(figsize=(12.8,6.2),layout='constrained',facecolor='white')
    fig.suptitle('B0 可见轮廓 · 双目表面与声呐互证 · 未观测部分留空',fontproperties=bold,fontsize=18)
    xyz,faces=optical['xyz'],optical['faces']
    ax=fig.add_subplot(121,projection='3d',proj_type='ortho')
    ax.set_title('三维斜视 · 灰蓝为双目，深蓝为声呐也支持',fontproperties=regular)
    wide,wide_faces=all_stereo['xyz'],all_stereo['faces']
    ax.scatter(*wide.T,c='#91a3b2',s=3,depthshade=False,alpha=.4,linewidths=0)
    if len(wide_faces):
        ax.add_collection3d(Poly3DCollection(wide[wide_faces],facecolor='#9caeba',edgecolor='none',alpha=.47))
    ax.scatter(*xyz.T,c='#366779',s=4,depthshade=False,alpha=.63,linewidths=0)
    if len(faces):
        verts=xyz[faces]
        normals=np.cross(verts[:,1]-verts[:,0],verts[:,2]-verts[:,0])
        normals/=np.maximum(np.linalg.norm(normals,axis=1),1e-8)[:,None]
        shade=.48+.51*np.abs(normals @ np.array((-.57,-.57,.59)))
        surf=Poly3DCollection(verts,facecolor=np.outer(shade,(.37,.71,.81)),edgecolor='none',alpha=.93)
        ax.add_collection3d(surf)
    ax.view_init(22,39)
    ax.set_box_aspect(np.ptp(wide,axis=0)+.2)
    for fn,l in ((ax.set_xlabel,'局部 X（米）'),(ax.set_ylabel,'局部 Y（米）'),(ax.set_zlabel,'局部 Z（米）')):
        fn(l,fontproperties=regular)
    ax.tick_params(labelsize=8)
    bx=fig.add_subplot(122)
    bx.scatter(xyz[:,0],xyz[:,1],s=6,alpha=.45,c='#366779',linewidths=0,label='双目表面投影')
    bx.scatter(sound[:,0],sound[:,1],s=13,alpha=.86,c='#df832c',linewidths=0,label='原始声呐回波投影')
    bx.set_title('俯视 · 橙色独立声呐轮廓',fontproperties=regular)
    bx.set_xlabel('局部 X（米）',fontproperties=regular)
    bx.set_ylabel('局部 Y（米）',fontproperties=regular)
    bx.set_aspect('equal')
    bx.grid(alpha=.21)
    bx.legend(prop=regular)
    fig.savefig(path,dpi=165)
    plt.close(fig)


def plotly_html(path, base_html, optical, all_stereo, sound, caption):
    html=base_html.read_text()
    if '<script type="application/octet-stream" id="engine">' in html:
        engine=re.search(r'<script type="application/octet-stream" id="engine">([^<]+)</script>',html)[1]
        gzip.decompress(base64.b64decode(engine))
    else:
        engine=base64.b64encode(gzip.compress(base_html.read_bytes(),mtime=0)).decode()
    def coords(xyz):
        return np.round(xyz.astype(float),4).T.tolist()
    data=dict(confirmed=coords(optical['xyz']),mesh=optical['faces'].T.tolist(),stereo=coords(all_stereo['xyz']),
              stereo_mesh=all_stereo['faces'].T.tolist(),sonar=coords(sound))
    page='''<!doctype html><html lang="zh-CN"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>B0 可见三维轮廓</title>
<style>*{box-sizing:border-box}body{margin:0;background:#edf3f7;font-family:system-ui,sans-serif;color:#142f42}
header{padding:13px 20px;background:white;border-bottom:1px solid #cad9e0}h1{margin:0 0 4px;font-size:21px}
p{margin:4px 0;color:#365668;font-size:14px}#plot{min-height:420px;height:calc(100dvh - 145px)}
button{padding:5px 11px;margin:7px 8px 0 0;background:#f1f6fa;border:1px solid #acbeca;border-radius:5px;cursor:pointer}</style>
</head><body><header><h1>B0 可见三维轮廓</h1><p>__CAPTION__</p>
<p>拖动旋转，滚轮缩放。可点击图例切换双目与声呐。橙色回波是水平证据，不代表真实高度。</p>
<button id="iso" disabled>斜视</button><button id="side" disabled>侧视</button><button id="top" disabled>俯视</button></header>
<div id="plot">正在加载实际观测数据…</div>
<script type="application/octet-stream" id="engine">__ENGINE__</script>
<script>
(async()=>{const dom=document.getElementById('plot');try{
const bytes=Uint8Array.from(atob(document.getElementById('engine').textContent.trim()),b=>b.charCodeAt(0));
const src=await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).text();
const script=document.createElement('script');script.text=src;document.head.appendChild(script);
const data=__DATA__;
function xyz(coords){const [x,y,z]=coords;return {x,y,z};}
const samples=(coords,name,color,size,opacity,visible)=>({...xyz(coords),type:'scatter3d',mode:'markers',name,
 marker:{color,size,opacity},visible,hovertemplate:'X %{x:.2f} m<br>Y %{y:.2f} m<br>Z %{z:.2f} m<extra></extra>'});
const [i,j,k]=data.mesh;
const tris={...xyz(data.confirmed),i,j,k,type:'mesh3d',flatshading:true,name:'声呐互证的双目面片',
 color:'#559ab1',opacity:.92,showlegend:true,lighting:{ambient:.51,diffuse:.83,roughness:.9,specular:.12}};
const [wi,wj,wk]=data.stereo_mesh;
const wider={...xyz(data.stereo),i:wi,j:wj,k:wk,type:'mesh3d',flatshading:true,name:'多视角复核的双目面片',
 color:'#aeb9c5',opacity:.5,showlegend:true,lighting:{ambient:.6,diffuse:.7,roughness:.9,specular:.1}};
const directions={iso:{x:1.55,y:1.25,z:1.05},side:{x:.04,y:-2.1,z:.11},top:{x:.006,y:.008,z:2.1}};
const axis=name=>({title:name,showbackground:true,backgroundcolor:'#e9f0f5',gridcolor:'#b8cfdb'});
dom.replaceChildren();
await Plotly.newPlot(dom,[wider,tris,samples(data.confirmed,'互证双目点','#326178',2,.65,true),
 samples(data.sonar,'声呐回波投影','#d88226',3,.9,true),
 samples(data.stereo,'全部复核双目点（点图）','#4a6e8d',2,.34,'legendonly')],
 {margin:{l:0,r:0,t:9,b:0},paper_bgcolor:'#edf3f7',legend:{x:0,y:1.05,orientation:'h'},
 scene:{aspectmode:'data',dragmode:'orbit',camera:{eye:directions.iso,projection:{type:'orthographic'}},
 xaxis:axis('X 米'),yaxis:axis('Y 米'),zaxis:axis('Z 米')}},
 {responsive:true,scrollZoom:true,displaylogo:false});
for(const [id,eye] of Object.entries(directions)){const btn=document.getElementById(id);btn.disabled=false;
btn.onclick=()=>Plotly.relayout(dom,{'scene.camera.eye':eye});}
}catch(e){dom.textContent='当前浏览器无法加载交互图，请打开同目录的 PNG 图。';console.error(e);}})();
</script></body></html>'''
    import html as escape
    path.write_text(page.replace('__CAPTION__',escape.escape(caption)).replace('__ENGINE__',engine)
                    .replace('__DATA__',json.dumps(data,separators=(',',':'))))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('directory',type=Path)
    ap.add_argument('sonar',type=Path)
    ap.add_argument('--plotly-bundle',type=Path)
    args=ap.parse_args()
    d=args.directory
    source=load(d/'stereo_surface.npz')
    confirmed=load(d/'sonar_supported_surface.npz')
    echo_data=load(args.sonar)
    if any(str(y['frame'])!=str(source['frame']) or int(y['anchor_tick_ns'])!=int(source['anchor_tick_ns'])
           for y in (confirmed,echo_data)):
        raise ValueError('aligned frames and epochs required')
    sound=echo_data['xyz'][echo_data['support_sweeps']>=2]
    png(d/'measured-contours.png',confirmed,sound,source)
    export_ply(d/'measured-surface.ply',confirmed)
    export_ply(d/'multiview-stereo-surface.ply',source)
    if args.plotly_bundle:
        caption=(f'多视角双目面片 {len(source["faces"]):,} · 声呐互证面片 {len(confirmed["faces"]):,} · '
                 f'声呐回波 {len(sound):,} · 未观测区域留空')
        plotly_html(d/'measured-contours.html',args.plotly_bundle,confirmed,source,sound,caption)


if __name__=='__main__':
    main()
