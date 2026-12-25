"""Plot processed frames, small-motion decisions, and new grid content on one clock."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties


def plot(inputs, output):
    names=[]
    series=[]
    for name,path in inputs:
        names.append(name)
        series.append(json.loads(path.read_text()))
    if len({(x['lo_ns'],x['hi_ns'],x['source_run']) for x in series})!=1:
        raise ValueError('compare results from the same recorded source and task window')
    regular=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    bold=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc')
    fig,ax=plt.subplots(figsize=(12.2,1.0*len(series)+2.5),layout='constrained',dpi=150)
    fig.suptitle('B0 建图更新不是相机帧率',fontproperties=bold,fontsize=21)
    ymin,ymax=-.7,len(series)-.3
    ax.axvspan(0,3,color='#e9edf3',alpha=.8,zorder=0)
    labels=True
    for i,data in enumerate(reversed(series)):
        for kind,color,marker,label in [('small','#c59132','x','处理过，但位移太小'),
                                        ('change','#12736e','o','地图的栅格内容真的变了'),
                                        ('other','#637b8c','^','已处理，未改变栅格')]:
            keep=[r['relative_s'] for r in data['frames'] if
                  ('change' if r['changed_grid'] else 'small' if r['small_motion']==1 else 'other')==kind]
            if keep:
                ax.scatter(keep,[i]*len(keep),c=color,marker=marker,s=48,
                           label=label if labels else None,zorder=3)
        labels=False
        rate=data['changed_grid_hz']
        moving=data['motion_reporting']['rate_by_class']['moving']
        note=f'{data["changed_grid_count"]} 次 / {data["source_window_s"]:.2f} 秒\n全段 {rate:.2f} Hz · 运动段 {moving:.2f} Hz'
        ax.text(data['source_window_s']+.55,i,note,va='center',fontproperties=regular,color='#194552',fontsize=9.5)
    ax.set_yticks(range(len(names)),names[::-1],fontproperties=regular)
    ax.set_xlabel('任务开始后的采样时刻（秒）',fontproperties=regular)
    ax.set_ylim(ymin,ymax)
    ax.set_xlim(-.35,series[0]['source_window_s']+6.35)
    ax.grid(axis='x',alpha=.28)
    ax.legend(loc='upper center',bbox_to_anchor=(.46,1.12),prop=regular,frameon=False,ncol=3)
    ax.spines[['top','right','left']].set_visible(False)
    fig.savefig(output)
    plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run',action='append',nargs=2,metavar=('LABEL','JSON'),required=True)
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args()
    plot([(k,Path(v)) for k,v in args.run],args.output)


if __name__=='__main__':
    main()
