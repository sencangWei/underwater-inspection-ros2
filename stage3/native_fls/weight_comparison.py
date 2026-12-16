"""Compare two sealed, same-input B0 orbit replays at every task sample."""
import argparse
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def read_json(path):
    return json.loads(path.read_text())


def equivalent_sigma_mm(sigma):
    """Equal average scalar information, before Huber and geometric projection."""
    values=np.asarray(sigma,dtype=float)
    if not values.size or not np.all(np.isfinite(values) & (values>0)):
        raise ValueError('expected positive finite standard deviations')
    return float(np.mean(values**-2)**-.5)


def factor_rows(folder, report):
    values=[]
    for line in (folder/'on/native.log').read_text(errors='replace').splitlines():
        if '[B0_ORBIT_FACTOR]' not in line:
            continue
        row=dict(re.findall(r'(\w+)=(\S+)',line))
        ns=int(row['frame_ns'])
        if report['task_start_ns']<=ns<report['task_end_ns']:
            values.append(((ns-report['task_start_ns'])*1e-9,float(row.get('sigma_m',.012))*1000,
                           float(row['initial_sigma']),ns,int(row['end_ns']),int(row['p0']),int(row['p1'])))
    if not values or len(values)!=report['acoustic']['verification']['task_factors']:
        raise ValueError('missing weights')
    return np.asarray(values)


def information(rows):
    # Huber rho'(r^2) at insertion only. The solver re-evaluates it as poses change.
    weight=(12/rows[:,1])**2
    residual=np.abs(rows[:,2])
    scale=1.5/np.maximum(1.5,residual)
    return dict(count=len(rows), downweighted=int(np.sum(scale<1)),
                sum_relative=float(weight.sum()), initial_huber_sum_relative=float(weight@scale))


def compare(fixed, adaptive, output=None):
    output = adaptive if output is None else output
    output.mkdir(parents=True, exist_ok=True)
    trials = [fixed, adaptive]
    reports = [read_json(p/'orbit.json') for p in trials]
    data = [np.genfromtxt(p/'orbit.csv', names=True, delimiter=',', dtype=None, encoding='utf8')
            for p in trials]
    if not np.array_equal(data[0]['source_ns'], data[1]['source_ns']):
        raise ValueError('different evaluation timestamps')
    inputs = [read_json(p/arm/'checksums.json') for p in trials for arm in ('on','off')]
    if any(x != inputs[0] for x in inputs):
        raise ValueError('different replay bag')
    commands = [read_json(p/arm/'command.json') for p in trials for arm in ('on','off')]
    if any(c['config_sha256'] != commands[0]['config_sha256'] for c in commands):
        raise ValueError('different camera or estimator settings')
    if [c['env'].get('B0_FLS_ADAPTIVE','0') for c in commands[::2]] != ['0','1']:
        raise ValueError('expected fixed and adaptive orbit results')
    same = (fixed/'off/native-state.jsonl').read_bytes() == (adaptive/'off/native-state.jsonl').read_bytes()
    result = dict(identical_control_states=same, samples=len(data[0]), arms={})
    first=min(r['acoustic']['verification']['factor_elapsed_s'][0] for r in reports)
    before=data[0]['elapsed_s']<first
    if not np.any(before):
        raise ValueError('missing common pre-factor interval')
    for axis in ('radial','tangential'):
        key='on_'+axis+'_cm'
        if not np.all(np.isfinite([d[key][before] for d in data])):
            raise ValueError('invalid pre-factor errors')
    separation=10*np.hypot(*(data[0]['on_'+axis+'_cm'][before]-data[1]['on_'+axis+'_cm'][before]
                             for axis in ('radial','tangential')))
    result['pre_factor_max_separation_mm']=float(np.max(separation))
    result['pre_factor_positions_match']=bool(np.all(separation<1e-6))
    def prefix(folder):
        start=reports[0]['task_start_ns']
        return [line for line in (folder/'on/native-state.jsonl').read_bytes().splitlines()
                if (json.loads(line)['source_ns']-start)*1e-9<first]
    result['identical_pre_factor_states']=prefix(fixed)==prefix(adaptive)
    result['same_binary']=commands[0]['candidate_sha256']==commands[2]['candidate_sha256']
    labels = [('off',1,'关闭声呐','#606773'), ('on',0,'固定权重','#bc5b20'),
              ('on',1,'自适应权重','#007486')]
    if not same:
        labels.insert(0,('off',0,'旧版关闭声呐','#9185a2'))
    plt.rcParams.update({'font.family':'WenQuanYi Micro Hei','axes.unicode_minus':False})
    fig, axes = plt.subplots(3,1,figsize=(11,7),sharex=True,gridspec_kw={'height_ratios':[2,1.5,1]})
    fig.subplots_adjust(top=.85, bottom=.10, left=.10, right=.96, hspace=.23)
    fig.suptitle('双层绕柱   |   后端定位误差与声呐权重', x=.10, ha='left', fontsize=17)
    x = data[0]['elapsed_s']
    for ax in axes:
        ax.spines[['right','top']].set_visible(False)
        ax.grid(axis='y',alpha=.23)
        for phase in ('upper','lower'):
            t = x[data[0]['segment']==phase]
            ax.axvspan(t[0],t[-1],color='#edf6fc',zorder=-2)
        ax.set_xlim(0,x[-1])
    for arm,idx,name,color in labels:
        report = reports[idx]
        stats = report[arm]
        xy = data[idx][arm+'_xy_cm']*10
        tangent = abs(data[idx][arm+'_tangential_cm'])*10
        tail = data[idx]['active_s']>=162
        result['arms'][name] = dict(
            horizontal_rmse_mm=float(np.mean(xy*xy)**.5),
            horizontal_p95_mm=float(np.percentile(xy,95)),
            lower_p95_mm=10*stats['lower']['horizontal']['p95_cm'],
            last_10_active_s_p95_mm=float(np.percentile(xy[tail],95)),
            lower_radial_p95_mm=10*stats['lower']['radial']['p95_cm'],
            lower_tangential_p95_mm=10*stats['lower']['tangential']['p95_cm'],
            endpoint_mm=float(xy[-1]),
            layer_gap_mm=10*report['acoustic']['layers'][arm]['center_gap_cm'])
        axes[0].plot(x,xy,label=name,color=color,lw=1.15)
        axes[1].plot(x,tangent,color=color,lw=1.05)
    axes[0].legend(loc='lower right',bbox_to_anchor=(1.,1.),frameon=False,ncol=len(labels),fontsize=10)
    axes[0].set_ylabel('水平误差 (mm)')
    axes[1].set_ylabel('切向误差绝对值 (mm)')
    fixed_mm=int(commands[0]['env'].get('B0_FLS_FIXED_UM',12000))/1000
    fixed_rows = factor_rows(fixed,reports[0])
    adaptive_rows = factor_rows(adaptive,reports[1])
    if not np.allclose(fixed_rows[:,1],fixed_mm,rtol=0,atol=1e-8):
        raise ValueError('fixed weights disagree with configuration')
    times,sigma=adaptive_rows[:,:2].T
    result.update(fixed_sigma_mm=fixed_mm, equivalent_sigma_mm=equivalent_sigma_mm(sigma),
                  identical_factor_support=np.array_equal(fixed_rows[:,3:],adaptive_rows[:,3:]),
                  fixed_information=information(fixed_rows),
                  adaptive_information=information(adaptive_rows))
    axes[2].plot([times[0],times[-1]],[fixed_mm]*2,color='#bc5b20',lw=1)
    axes[2].scatter(times,sigma,s=7,color='#007486')
    axes[2].set_ylabel('声呐标准差 (mm)')
    axes[2].set_xlabel('任务时间 (s)     浅蓝区为上圈和下圈，标准差越小，约束越强')
    for ax in axes:
        ax.set_ylim(bottom=0)
    fig.savefig(output/'weights.png',dpi=150)
    plt.close(fig)
    with (output/'weights.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['elapsed_s','sigma_mm','relative_information_before_huber'])
        writer.writerows(zip(times,sigma,(12/sigma)**2))
    (output/'weights.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('fixed',type=Path)
    parser.add_argument('adaptive',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    print(json.dumps(compare(args.fixed,args.adaptive,args.output),ensure_ascii=False,indent=2))
