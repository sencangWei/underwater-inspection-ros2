"""Summarize matching route queries and render the archived voxel map."""
from collections import Counter
import json
from pathlib import Path
import sys
import numpy as np

from orbit_score import NAV, read
sys.path.insert(0,str(NAV.parents[1]))
from nav_view import export


def viewer(folder,trial):
    export(folder)
    path=folder/'navigation.html'
    text=path.read_text().replace('全场巡检 · 三维导航地图',f'主墩巡检 · 第 {trial} 轮导航地图')
    text=text.replace('第 51 轮滤波验证 · 未通过自主通行检查','规划旁路 · 未接管控制')
    with np.load(folder/'grid.npz') as grid:
        center=np.median(np.argwhere(grid['state']==1),axis=0)+.5
    text=text.replace("uniform('center'),nx/2,ny/2,nz/2","uniform('center'),"+','.join(map(str,center)))
    text=text.replace('zoom=1;dx=dy=0;', 'zoom=mode?1:2.85;dx=dy=0;')
    text=text.replace('show(drawVolume?0:1);','show(drawVolume?0:1);reset();')
    if (folder/'proposal.json').exists():
        query=json.loads((folder/'proposal.json').read_text())
        grid=json.loads((folder/'grid.json').read_text())
        if query['stamp']!=grid['stamp'] or query['frame']!=grid['frame']:
            raise ValueError('proposal does not match map')
        route=query['sides']['port']['path']
        if not route or query['path']:
            raise ValueError('expected a blocked front with a port candidate')
        text=text.replace('const palettes=', 'meta.passage.path='+json.dumps(route)+';\nconst palettes=')
        text=text.replace('方圆柱通道','左侧候选路线').replace('(3-x0)','(p[0]-x0)').replace('(1.3-y0)','(p[1]-y0)')
        text=text.replace("location.hash==='#passage'",'true').replace('zoom=3.1','zoom=5.5')
    else:
        text=text.replace('白实线为本层候选路线，虚线为其他深度投影。执行检查未通过。','本层显示规划代价。候选路线未交给控制器。')
    path.write_text(text)


def summarize(run,folder):
    events=read(run/'pilot.jsonl')
    start,end=[e['source_ns'] for e in events if e['event'] in ('task_started','task_finished')]
    route_file=folder/'choices/routes.jsonl'
    if not route_file.exists():
        route_file=folder/'routes.jsonl'
    rows=[r for r in read(route_file) if start<=r['stamp']<end and r['live']]
    if not rows:
        raise ValueError('no in-task live queries')
    diagnostic=folder/'coverage/routes.jsonl'
    checks={r['stamp']:r for r in read(diagnostic if diagnostic.exists() else route_file)}
    def directions(r):
        return dict(forward=r,**r['sides'])
    result=dict(queries=len(rows),first_elapsed_s=(rows[0]['stamp']-start)*1e-9,
                last_elapsed_s=(rows[-1]['stamp']-start)*1e-9,
                query_ms_p50_p95=np.percentile([r['query_ms'] for r in rows],[50,95]).tolist(),
                alternatives=sum(not r['path'] and any(v['path'] for v in r['sides'].values()) for r in rows))
    for key in ('forward','port','starboard'):
        tests=[directions(r)[key] for r in rows]
        coverage=Counter()
        for query in tests:
            audit=directions(checks[query['stamp']])[key]
            if audit['path']!=query['path'] or audit['probe']['reason']!=query['probe']['reason']:
                raise ValueError('diagnostic replay mismatch')
            coverage.update(audit['probe']['coverage'])
        result[key]=dict(paths=sum(bool(r['path']) for r in tests),
                         free_centerlines=sum(bool(r['path']) and r['unknown']==r['pending']==0 for r in tests),
                         strict=sum(r['strict_path'] for r in tests),coverage=coverage,
                         reasons=Counter(r['probe']['reason'] for r in tests))
    (folder/'report.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result)


if __name__=='__main__':
    run,folder=map(Path,sys.argv[1:])
    summarize(run,folder)
    for p in (folder,folder/'turn',folder/'coverage/turn'):
        if (p/'grid.npz').exists():
            viewer(p,run.name.split('_')[-1])
