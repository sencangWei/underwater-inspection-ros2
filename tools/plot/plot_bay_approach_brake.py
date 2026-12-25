"""Plot offline braking evidence with the original position and speed scales."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from pathlib import Path

from matplotlib import font_manager, pyplot as plt
import numpy as np

from pipe_functional_bay import BAY_OBSERVED_START_KNOTS


def plot(inputs, output, font):
    font_manager.fontManager.addfont(str(font))
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    fig, axes = plt.subplots(2,1,sharex=True,figsize=(9,6),layout='constrained')
    colors = ('#ad3f37','#126a71','#30529e')
    for (label,path), color in zip(inputs,colors):
        rows = np.genfromtxt(path,delimiter=',',names=True,dtype=None,encoding='utf-8')
        for source, linestyle in (('truth','-'),('estimated','--')):
            data = rows[rows['source']==source]
            if not len(data):
                raise ValueError(f'{path} lacks {source} traces')
            for ax, key in zip(axes,('forward_m','forward_speed_mps')):
                ax.plot(data['task_s'],data[key],linestyle,color=color,linewidth=1.55,
                        label=f'{label} · '+('真值评测' if source=='truth' else '估计反馈'))
    axes[0].axhline(float(BAY_OBSERVED_START_KNOTS[-1,1]),color='#717a89',linestyle=':',label='目标站位')
    axes[0].axhline(.93,color='#583b31',linestyle=':',label='本工况估计走廊线')
    axes[1].axhline(0.,color='#717a89',linewidth=.8)
    axes[0].legend(ncol=2,fontsize=9)
    axes[0].set_ylabel('沿进站方向的位移 / m')
    axes[1].set_ylabel('沿进站方向的速度 / m/s')
    axes[1].set_xlabel('任务仿真时间 / s')
    for ax in axes:
        ax.grid(alpha=.18)
    fig.suptitle('B0 入口接近 · 纵向限推对照',fontweight='bold')
    fig.savefig(output,dpi=160)
    plt.close(fig)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--trial',action='append',nargs=2,metavar=('LABEL','CSV'),required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--font',type=Path,default=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'))
    args = ap.parse_args()
    if len(args.trial)>3:
        ap.error('compare only up to three trials')
    plot(args.trial,args.out,args.font)
