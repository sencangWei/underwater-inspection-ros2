"""Draw the two repeated pairs from scored native messages, without smoothing."""
import json
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def report(folder):
    plt.rcParams.update({'font.family':'WenQuanYi Micro Hei','axes.unicode_minus':False})
    fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True,sharey=True)
    fig.subplots_adjust(left=.08,right=.97,top=.83,bottom=.14,hspace=.36)
    fig.suptitle('第 149 轮  |  SVIn2 后端水平位置误差',x=.08,ha='left',fontsize=17)
    fig.text(.08,.89,'同一录包两次回放   ·   灰色为原始采集暂停区间   ·   底部蓝线为加入声呐约束的时刻',fontsize=10)
    stamps=None
    for ax,rep in zip(axes,('a','b')):
        root=folder/rep
        result=json.loads((root/'comparison.json').read_text())
        for arm,label,color in [('off','关闭声呐','#bc4f31'),('on','开启声呐','#007e91')]:
            rows=np.genfromtxt(root/arm/'task-errors.csv',delimiter=',',names=True)
            if stamps is None:
                stamps=rows['source_ns']
            assert np.array_equal(stamps,rows['source_ns'])
            p95=np.percentile(rows['horizontal_cm'],95)
            assert abs(p95-result[arm]['xy']['p95_cm'])<1e-6
            ax.plot(rows['elapsed_s'],rows['horizontal_cm'],color=color,lw=1.3,
                    label=f'{label}   P95  {p95:.2f} cm')
        ax.fill_between(rows['elapsed_s'],0,1,where=rows['capture_paused']>0,
                        transform=ax.get_xaxis_transform(),color='#e1e5e8',step='post',zorder=-1)
        log=(root/'on/native.log').read_text(errors='replace')
        times=[(int(t)-result['task_start_ns'])*1e-9 for t in re.findall(r'\[B0_FLS_FACTOR\] frame_ns=(\d+)',log)]
        ax.vlines(times,0,.035,transform=ax.get_xaxis_transform(),color='#007e91',lw=.7)
        ax.set(xlim=(0,result['task_duration_s']),ylim=(0,None),ylabel='水平误差 (cm)')
        ax.legend(loc='lower right',bbox_to_anchor=(1.,1.),frameon=False,ncol=2,fontsize=9)
        ax.set_title('回放 '+rep.upper(),loc='left',fontsize=11)
        ax.grid(axis='y',alpha=.25)
        ax.spines[['top','right']].set_visible(False)
    axes[-1].set_xlabel('任务时间 (s)')
    fig.savefig(folder/'horizontal.png',dpi=145)
    plt.close(fig)


if __name__=='__main__':
    report(Path(sys.argv[1]))
