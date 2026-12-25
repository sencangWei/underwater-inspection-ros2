"""Score a frozen B0 RTAB graph against offline truth, without publishing ROS input."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
import json
from pathlib import Path
import sqlite3
import zlib

import numpy as np
from scipy.spatial.transform import Rotation

from score_surface_reconstruction import truth_at, truth_poses


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


def align_se3(estimated, reference):
    delta = reference.mean(axis=0)
    center = estimated.mean(axis=0)
    u, _, v = np.linalg.svd((estimated-center).T @ (reference-delta))
    handedness = np.linalg.det(u @ v)
    return (estimated-center) @ u @ np.diag([1., 1., handedness]) @ v + delta


def trajectory_metrics(raw, opt, reference, anchor):
    # One shared initial gauge, not a separately fitted transform for each path.
    p, r, truth_p, truth_r = anchor
    gauge = truth_r * r.inv()
    result = {}
    for name, seq in (('unoptimized', raw), ('optimized', opt)):
        fixed_errors = gauge.apply(seq-p) + truth_p-reference
        aligned_errors = align_se3(seq, reference)-reference
        result[name] = {
            'first_raw_pose_gauge_rmse_m': rms(np.linalg.norm(fixed_errors, axis=1)),
            'first_raw_pose_gauge_z_rmse_m': rms(fixed_errors[:, 2]),
            'independent_se3_rms_m': rms(np.linalg.norm(aligned_errors, axis=1)),
        }
    return result


def matrix(blob):
    result = np.frombuffer(blob, dtype='<f4').reshape(3,4)
    if not np.isfinite(result).all() or abs(np.linalg.det(result[:, :3])-1.) > 1e-3:
        raise ValueError('invalid RTAB graph transform')
    return result


def pair_delta(a, b, ga, gb):
    d = Rotation.from_matrix(a[:, :3]).inv().apply(b[:, 3]-a[:, 3])
    ref = ga[0].inv().apply(gb[1]-ga[1])
    return dict(position_change_m=float(np.linalg.norm(d)), truth_position_change_m=float(np.linalg.norm(ref)),
                relative_position_error_m=float(np.linalg.norm(d-ref)))


def score(source, graph):
    run = json.loads((source/'summary.json').read_text())
    if (run.get('case'), run.get('feedback_source'), run.get('capture_complete'),
            run.get('trial_run_completed')) != ('B0', 'svin2', True, True):
        raise ValueError('expected a complete original B0 SVIn2 recording')
    events = {line['event']:line for line in map(json.loads,(source/'pilot.jsonl').read_text().splitlines())}
    start,end = (events[k]['source_ns'] for k in ('task_started','task_finished'))
    (bag,) = (source/'raw').glob('*.db3')
    truth = truth_poses(bag)
    with sqlite3.connect(graph.resolve().as_uri()+'?mode=ro',uri=True) as db:
        nodes = {i:(round(stamp*1e9),matrix(value)) for i,stamp,value in db.execute(
            'SELECT id,stamp,pose FROM Node WHERE id>0 AND stamp>0')}
        ids, poses = db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        opt_ids = np.frombuffer(zlib.decompress(ids),dtype='<i4')
        pose_bytes = zlib.decompress(poses)
        if len(pose_bytes) != 48*len(opt_ids):
            raise ValueError('unexpected optimized poses extent')
        optimized = {int(i):matrix(pose_bytes[k*48:(k+1)*48]) for k,i in enumerate(opt_ids) if i>0}
        links = {(*sorted((a,b)),t) for a,b,t in db.execute(
            'SELECT from_id,to_id,type FROM Link WHERE type IN (1,2)')}
    combined = sorted((tick,i,raw) for i,(tick,raw) in nodes.items() if start<=tick<=end and i in optimized)
    if len(combined)<6:
        raise ValueError('insufficient stage-3 poses to score')

    def lookup(tick):
        rotation,position = truth_at(truth,tick)
        return rotation * Rotation.from_euler('x',np.pi), position

    first = combined[0]
    anchor_truth = lookup(first[0])
    metrics = trajectory_metrics(np.array([raw[:,3] for _,_,raw in combined]),
                                np.array([optimized[i][:,3] for _,i,_ in combined]),
                                np.array([lookup(t)[1] for t,_,_ in combined]),
                                (first[2][:,3], Rotation.from_matrix(first[2][:,:3]),anchor_truth[1],anchor_truth[0]))
    diagnostics = []
    for a,b,kind in sorted(links):
        if a not in nodes or b not in nodes:
            raise ValueError('stored closure endpoints not in graph')
        at, ar = nodes[a]
        bt, br = nodes[b]
        item = dict(nodes=[a,b], category='visual_bow' if kind==1 else 'odometry_nearby_spatial',
                    source_ns=[at,bt], task_seconds=[(t-start)/1e9 for t in (at,bt)],
                    endpoint_pair_within_task=all(start<=t<=end for t in (at,bt)),
                    reference_delta_s=abs(bt-at)/1e9)
        if a in optimized and b in optimized:
            ref_a,ref_b = lookup(at),lookup(bt)
            item.update(unoptimized=pair_delta(ar,br,ref_a,ref_b),
                        optimized=pair_delta(optimized[a],optimized[b],ref_a,ref_b))
        diagnostics.append(item)
    return dict(source=str(source), graph=str(graph), task_start_ns=start, task_end_ns=end,
                compared_keyframes=len(combined), graph_constraint_counts=dict(Counter(d['category'] for d in diagnostics)),
                links=diagnostics, same_keyframe_trajectory_metrics=metrics,
                truth_scope='read-only offline metric scoring after graph closed; no truth provided to map or controller',
                scope='One capture. Position only, no route selection using truth, optimized vs raw graph; not §7 full qualification.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('graph',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    with a.output.open('x') as out:
        json.dump(score(a.source.resolve(),a.graph.resolve()),out,indent=2,allow_nan=False)
        out.write('\n')


if __name__=='__main__':
    main()
