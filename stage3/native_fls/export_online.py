"""Pack the two actual map streams. Scene mesh is a separate viewer layer."""
import json
from pathlib import Path
import sys
import numpy as np
from orbit_score import NAV, read, task_clock

TRIALS=NAV.parents[2]
sys.path.insert(0,str(TRIALS/'site48'))
from export_site import write_ply, encode, pack, scene


def export(run,out):
    events=read(run/'pilot.jsonl')
    start,=[e['source_ns'] for e in events if e['event']=='task_started']
    finish,=[e for e in events if e['event']=='task_finished']
    scans=sorted((int(p.stem),kind,p) for kind,name in [(1,'stereo_cloud'),(2,'fls_cloud')]
                 for p in (run/name).glob('[0-9]*.npz') if start<=int(p.stem)<finish['source_ns'])
    active,paused=task_clock(np.array([s for s,_,_ in scans]),start,events,finish)
    status=json.loads((run/'fls_cloud/status.json').read_text())
    epoch=status['epoch']
    data=bytearray()
    path=[]
    frames=[]
    for (stamp,kind,file),t,hold in zip(scans,active,paused):
        with np.load(file) as f:
            if str(f['epoch'])!=epoch:
                raise ValueError('map frame changed')
            elapsed=(stamp-start)*1e-9
            phase='other'
            if not hold:
                if 34<=t<94:
                    phase='upper'
                elif 112<=t<172:
                    phase='lower'
            if kind==1:
                path.append([elapsed,*f['body_xyz']])
            xyz=f['xyz']
            frames.append([elapsed,len(data)//16,len(xyz),kind,phase])
            data.extend(pack(xyz,f['rgb'] if kind==1 else [255,169,66],kind))
    out.mkdir(exist_ok=True,parents=True)
    # Preserve every published 2.5 cm voxel endpoint and its original source tag.
    native=np.fromfile(run/'fls_cloud/points.bin',dtype='u1').reshape(-1,20)
    if not np.array_equal(np.bincount(native[:,16]),[0,status['stereo'],status['fls']]):
        raise ValueError('unexpected native map source counts')
    blob=native[:,:16].copy()
    blob[:,12:15]=native[:,14:11:-1]
    blob[:,15]=native[:,16]
    write_ply(out/'native.ply',blob.tobytes())
    mesh,spawn,_=scene(run/'config_snapshot')
    meta=dict(done=finish['task_reference_completed'],spawn=spawn,frames=frames,path=path,epoch=epoch)
    html=(TRIALS/'global47/template.html').read_text()
    trial=run.name.split('_')[-1]
    for old,new in [('RUN 38','RUN '+trial),('Stonefish 38','Stonefish '+trial),
                    ('双墩水域 · 全局点云','主墩双层巡检 · 在线融合'),
                    ('双墩水域 · 全局建图','主墩双层巡检'),
                    ('上层 8 帧补处理 · 航迹取自定位输出','原始观测点 · 在线 SVIn2 航迹'),
                    ('window.onresize=render;home()', "window.onresize=render;$('closeup').click()")]:
        html=html.replace(old,new)
    html=html.replace('__META__',json.dumps(meta,allow_nan=False)).replace('__SCENE__',encode(mesh))
    (out/'viewer.html').write_text(html.replace('__POINTS__',encode(data)))
    print('stereo and sonar observations', [sum(f[2] for f in frames if f[3]==i) for i in (1,2)])


if __name__=='__main__':
    export(*map(Path,sys.argv[1:]))
