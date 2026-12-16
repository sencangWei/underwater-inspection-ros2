"""Plot per-message errors and acoustic insertion times from paired replay scores."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np


def report(folder):
    plt.rcParams.update({'font.family':'WenQuanYi Micro Hei','axes.unicode_minus':False})
    pairs=[path.parent for path in sorted(folder.glob('*/orbit.json'))]
    if not pairs:
        raise ValueError('missing scored trials')
    fig,axes=plt.subplots(3,len(pairs),figsize=(10 if len(pairs)==1 else 13,7),
                          squeeze=False,sharex=True,sharey='row')
    fig.subplots_adjust(left=.075,right=.98,top=.82,bottom=.11,hspace=.28,wspace=.09)
    fig.suptitle('主柱双层巡检   |   SVIn2 原生输出误差',x=.075,ha='left',fontsize=18)
    fig.text(.075,.896,'上层和下层区间以浅蓝色标出，灰色为采集时暂停。首行底部竖线表示声呐约束加入后端的时刻。',fontsize=10)
    for col,root in enumerate(pairs):
        stats=json.loads((root/'orbit.json').read_text())
        rows=np.genfromtxt(root/'orbit.csv',names=True,delimiter=',',dtype=None,encoding='utf8')
        t=rows['elapsed_s']
        for i,(key,label) in enumerate([('xy','水平误差'),('radial','径向误差'),('tangential','切向误差')]):
            ax=axes[i,col]
            for f,name,color in [('off','关闭声呐约束','#b94b2a'),('on','开启声呐约束','#006885')]:
                values=abs(rows[f+'_'+key+'_cm'])
                assert np.isclose(np.percentile(values,95),stats[f]['full']['horizontal' if i==0 else key]['p95_cm'])
                ax.plot(t,values,color=color,lw=1.,label=name)
            for lo,hi in [(34,94),(112,172)]:
                sel=(rows['active_s']>=lo)&(rows['active_s']<hi)
                ax.axvspan(t[sel][0],t[sel][-1],color='#e9f5fa',zorder=-2)
            ax.fill_between(t,0,1,where=rows['segment']=='pause',step='post',
                            transform=ax.get_xaxis_transform(),color='#c8cfd2',zorder=-1)
            ax.grid(axis='y',alpha=.22)
            ax.spines[['top','right']].set_visible(False)
            ax.set(xlim=(0,t[-1]),ylim=(0,None))
            if not col:
                ax.set_ylabel(label+' (cm)')
        axes[0,col].vlines(stats['acoustic']['verification']['factor_elapsed_s'],0,.05,
                           transform=axes[0,col].get_xaxis_transform(),color='#006885',lw=.6)
        axes[0,col].set_title('回放 '+root.name.upper() if len(pairs)>1 else
                              f"共 {stats['common_task']} 个同步时刻",loc='left',fontsize=11)
        axes[0,col].legend(loc='lower right',bbox_to_anchor=(1.,1.),frameon=False,ncol=2,fontsize=9)
        axes[2,col].set_xlabel('任务时间 (s)')
    fig.savefig(folder/'orbit-errors.png',dpi=150)
    plt.close(fig)


def profiles(root):
    """One actual measured endpoint per valid ping in the original local frame."""
    data=json.loads((root/'orbit.json').read_text())['acoustic']['layers']
    fig,axes=plt.subplots(1,2,figsize=(10,5.4),sharex=True,sharey=True)
    fig.subplots_adjust(left=.09,right=.98,bottom=.13,top=.78,wspace=.12)
    fig.suptitle('主柱水平截面   |   实测声呐落点',x=.09,ha='left',fontsize=17)
    fig.text(.09,.882,'每个点对应一次有效回波，按各自原生位姿投影。两层未做独立对齐，未补点。',fontsize=10)
    for ax,arm,label in zip(axes,('off','on'),('关闭声呐约束','开启声呐约束')):
        rows=np.genfromtxt(root/arm/'observed-profiles.csv',names=True,delimiter=',')
        for layer,name,color in [(1,'上圈','#007889'),(2,'下圈','#d25b16')]:
            mask=rows['layer']==layer
            ax.scatter(rows['x_m'][mask],rows['y_m'][mask],c=color,s=4,alpha=.65,
                       linewidths=0,label=name)
        gap=data[arm]['center_gap_cm']*10
        ax.set_title(f'{label}    柱心间距 {gap:.2f} mm',fontsize=11)
        ax.set_aspect('equal',adjustable='box')
        ax.grid(alpha=.18)
        ax.set_xlabel('原生 X (m)')
        ax.legend(loc='center',frameon=False,markerscale=4)
    axes[0].set_ylabel('原生 Y (m)')
    fig.savefig(root/'profiles.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    folder=Path(sys.argv[1])
    report(folder)
    for file in folder.glob('*/orbit.json'):
        profiles(file.parent)
