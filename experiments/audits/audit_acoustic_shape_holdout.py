"""Compare circle and oriented rectangle on independent B0 echo sweeps."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree


# Chosen on the unlabelled full-scene XY plot, before fitting either shape.
# The compact middle cluster is isolated from the upper-left and lower-right.
ROI = np.array([[2.70, -1.12], [4.75, 1.10]])
FOLDS = 5
BLOCK = 3
REPEAT_RADIUS_M = .15
REPEAT_DELAY_NS = 1_000_000_000
SOFT_L1_SCALE_M = .05


def repeat_mask(xy, sweep, ticks, bounds):
    nearby = cKDTree(xy).query_ball_point(xy, REPEAT_RADIUS_M)
    return np.array([
        any(sweep[i] != sweep[j] and abs(int(ticks[i])-int(ticks[j])) >= REPEAT_DELAY_NS
            and bounds[i, 0] <= bounds[j, 1] and bounds[j, 0] <= bounds[i, 1]
            for j in neighbors)
        for i, neighbors in enumerate(nearby)
    ], dtype=bool)


def split(sweep, ticks, fold):
    test_groups = np.unique(sweep[(sweep // BLOCK) % FOLDS == fold])
    test = np.isin(sweep, test_groups)
    # Separate nearby pass leftovers and turnarounds from the holdout.
    separated = ~np.isin(sweep, np.concatenate((test_groups-1, test_groups, test_groups+1)))
    seconds = ((ticks - ticks.min()) / 1e9)[:, None]
    delta = cKDTree(seconds[test]).query(seconds)[0]
    train = separated & (delta >= REPEAT_DELAY_NS / 1e9)
    return train, test


def rotation(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array(((c, -s), (s, c)))


def circle_distance(p, xy):
    return np.linalg.norm(xy-p[:2], axis=1)-p[2]


def rectangle_distance(p, xy):
    # Euclidean signed boundary distance. Absolute value penalizes interior
    # and exterior errors identically, as with the circular boundary.
    a, ratio, theta = p[2:]
    d = abs((xy-p[:2]) @ rotation(theta)) - [a, a*ratio]
    return np.linalg.norm(np.maximum(d, 0.), axis=1) + np.minimum(d.max(axis=1), 0.)


def fit(xy):
    lo, hi = ROI
    center = (xy.max(axis=0)+xy.min(axis=0))/2
    circle = least_squares(circle_distance, [*center, .65], args=(xy,),
                           bounds=([*lo, .25], [*hi, 1.25]), loss='soft_l1', f_scale=SOFT_L1_SCALE_M)
    box = min((least_squares(rectangle_distance, [*center, a, .78, theta], args=(xy,),
                            bounds=([*lo, .35, .45, -np.pi], [*hi, 1.25, 1., np.pi]),
                            loss='soft_l1', f_scale=SOFT_L1_SCALE_M)
               for theta in np.linspace(-np.pi/2, np.pi/2, 10, endpoint=False)
               for a in (.55, .85)), key=lambda opt: opt.cost)
    if not circle.success or not box.success:
        raise RuntimeError('a candidate fit did not converge')
    return circle.x, box.x


def scores(errors, sweep):
    medians = [np.median(errors[sweep == j]) for j in np.unique(sweep)]
    return dict(median_m=float(np.median(errors)),
                p90_m=float(np.percentile(errors, 90)),
                mean_per_sweep_median_m=float(np.mean(medians)))


def compare(source):
    with np.load(source, allow_pickle=False) as z:
        if str(z['frame']) != 'stage3_odom':
            raise ValueError('expected start-aligned stage3_odom echoes')
        xy = z['xyz'][:, :2]
        sweep, ticks, bands = [z[k] for k in ('sweep_id', 'tick_ns', 'possible_z_m')]
    roi = np.logical_and(xy >= ROI[0], xy <= ROI[1]).all(axis=1)
    xy, sweep, ticks, bands = (a[roi] for a in (xy, sweep, ticks, bands))
    if not len(xy) or not np.isfinite(xy).all():
        raise ValueError('expected finite horizontal echoes in the fixed crop')
    folds, residuals, representatives = [], [], []
    for i in range(FOLDS):
        train, test = split(sweep, ticks, i)
        for mask in (train, test):
            mask[mask] = repeat_mask(xy[mask], sweep[mask], ticks[mask], bands[mask])
        if min(train.sum(), test.sum()) < 12:
            raise ValueError(f'fold {i} has insufficient independently repeated echoes')
        circ, box = fit(xy[train])
        c_error, r_error = abs(circle_distance(circ, xy[test])), abs(rectangle_distance(box, xy[test]))
        folds.append(dict(fold=i, train_sweeps=np.unique(sweep[train]).tolist(),
                          test_sweeps=np.unique(sweep[test]).tolist(), train_echoes=int(train.sum()),
                          test_echoes=int(test.sum()), circle_parameters=circ.tolist(),
                          rectangle_parameters=box.tolist(), circle=scores(c_error, sweep[test]),
                          rectangle=scores(r_error, sweep[test])))
        residuals.append((sweep[test], c_error, r_error))
        representatives.append((xy[train], xy[test], circ, box))
    s, c, r = map(np.concatenate, zip(*residuals))
    summary = dict(source=str(source), scope='recorded 2D silhouette inference only; never a 3D map',
                   geometry_truth_used=False, roi_xy_local_m=ROI.tolist(), roi_echoes=len(xy),
                   roi_rule='fixed axis-aligned crop isolating a measured cluster, chosen from unlabelled XY before fit',
                   folds=folds, block_sweeps=BLOCK, embargo_neighbor_sweeps=1, embargo_time_s=1.,
                   independent_repeat_gate='within each partition only; distinct sweep, 15 cm XY, >=1 s, height bands overlap',
                   loss='soft_l1', loss_scale_m=SOFT_L1_SCALE_M,
                   score='absolute shortest XY distance to either boundary on the very same held-out echoes',
                   heldout_echoes=len(s), heldout_unique_sweeps=len(set(s)),
                   circle=scores(c, s), rectangle=scores(r, s),
                   circle_winning_folds=sum(x['circle']['median_m']<x['rectangle']['median_m'] for x in folds))
    return summary, representatives[0]


def plot(path, data, summary):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(), 'axes.unicode_minus':False})
    train, test, circle, box = data
    angle = np.linspace(0., 2*np.pi, 480)
    circ = circle[:2] + circle[2]*np.stack((np.cos(angle),np.sin(angle)),axis=1)
    half = np.array([box[2],box[2]*box[3]])
    corners = np.array([[-1,-1],[-1,1],[1,1],[1,-1],[-1,-1]])*half @ rotation(box[4]).T + box[:2]
    rect = np.concatenate([np.linspace(start,end,120) for start,end in zip(corners,corners[1:])])
    fig, axes = plt.subplots(1,2,figsize=(11.2,5.3),layout='constrained')
    for ax, curve, key, label in zip(axes,(circ,rect),('circle','rectangle'),('圆形假设','可旋转矩形假设')):
        ax.scatter(train[:,0],train[:,1],s=8,alpha=.30,color='#7c8d99',label='参与拟合的回波')
        ax.scatter(test[:,0],test[:,1],s=13,alpha=.78,color='#245b86',label='未参与拟合的回波')
        # A model also predicts unobserved sectors; hide them explicitly.
        d = cKDTree(test).query(curve)[0]
        ax.plot(*np.where((d <= .20)[:,None],curve,np.nan).T,color='#b24133',lw=2.,label='仅画留出点附近的拟合边界')
        ax.set(xlim=ROI[:,0],ylim=ROI[:,1],xlabel='局部前向 / 米', ylabel='局部左向 / 米',aspect='equal')
        ax.set_title(f'{label} · 5 折留出中位误差 {summary[key]["median_m"]*100:.1f} 厘米')
        ax.grid(alpha=.22)
        ax.legend(loc='upper left',fontsize=8)
    fig.suptitle('第 04 趟 Ping360 · 水平形状留出对照\n示例第 1 折，不补未观测侧，不推断高度')
    fig.savefig(path,dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    summary, data = compare(args.source)
    args.output.mkdir(parents=True,exist_ok=True)
    with (args.output/'holdout-summary.json').open('x') as f:
        json.dump(summary,f,indent=2)
        f.write('\n')
    plot(args.output/'circle-vs-rectangle-holdout.png',data,summary)
    print(json.dumps({k:v for k,v in summary.items() if k != 'folds'},indent=2))
