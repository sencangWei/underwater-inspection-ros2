"""Score nested monotonic marginalization spans without mixing clock domains."""

import argparse
import json
from pathlib import Path
import re

import numpy as np

from audit_b0_native_latency import metrics, samples


EVENT = re.compile(r'\[B0_MARGINAL_LATENCY\] (.*)')
FIELD = re.compile(r'(\w+)=(-?\d+)')
PHASES = (
    'total_ns','setup_ns','state_scan_ns','pose_scan_ns','landmark_scan_ns','frame_erase_ns',
    'add_residual_ns','residual_setup_ns','residual_resize_ns','residual_linearize_ns','residual_accumulate_ns',
    'eliminate_ns','eliminate_setup_ns','landmark_schur_ns','dense_schur_ns',
    'eliminate_cleanup_ns','rebuild_ns','rebuild_setup_ns','prior_eigen_ns','prior_reconstruct_ns','reattach_ns',
)
COUNTS = (
    'states_before','landmarks_before','frames_out','blocks_out','add_residual_count','resize_count',
    'landmark_dim_out','dense_dim_out','hessian_dim_in','prior_dim',
)


def parse_marginal(lines, lo, hi):
    result = {}
    for line in lines:
        match = EVENT.search(line)
        if not match:
            continue
        fields = {k:int(v) for k,v in FIELD.findall(match[1])}
        tick = fields.pop('frame_ns')
        if not lo<=tick<=hi:
            continue
        needed = (*PHASES,*COUNTS,'success')
        if tick in result or not all(k in fields and fields[k]>=0 for k in needed):
            raise ValueError(f'duplicate or malformed marginal trace at {tick}')
        if fields['success']!=1:
            raise ValueError(f'marginalization did not report success at {tick}')
        result[tick] = fields
    return result


def distribution(rows):
    return {key.removesuffix('_ns')+('_ms' if key in PHASES else ''):dict(
        n=len(values),median=float(np.median(values)),p95=float(np.percentile(values,95)),
        maximum=float(max(values))) for key in (*PHASES,*COUNTS)
        for values in [[r[key]/(1e6 if key in PHASES else 1) for r in rows]]}


def audit(replay):
    cfg = json.loads((replay/'command.json').read_text())
    outcome = json.loads((replay/'summary.json').read_text())
    if not outcome['completed'] or cfg['truth_or_actuation_replayed']:
        raise ValueError('expected completed native-only timing replay')
    source = Path(cfg['source'])
    events = [json.loads(row) for row in (source/'pilot.jsonl').read_text().splitlines()]
    lo = next(e['source_ns'] for e in events if e['event']=='task_started')
    terminal = 'run_failed' if cfg['terminated_diagnostic'] else 'task_finished'
    hi = next(e['source_ns'] for e in events if e['event']==terminal)
    lines = (replay/'native.log').read_text(errors='replace').splitlines()
    trace = parse_marginal(lines,lo,hi)
    frame_rows,_ = metrics(samples(lines,lo,hi))
    if not trace or not frame_rows or not trace.keys()&{r['source_ns'] for r in frame_rows}:
        raise ValueError('missing exact stamp linkage to native frame traces')
    native_by_stamp = {r['source_ns']:r for r in frame_rows}
    # Timing records a nested call and then the whole call in ThreadedKFVio.
    # A negative outer-minus-inner value means a correlation/boundary error.
    joined = {t:r for t,r in trace.items() if t in native_by_stamp}
    if any(r['total_ns']/1e6>native_by_stamp[t]['marginal_ms'] for t,r in joined.items()):
        raise ValueError('marginal internal timer is outside its parent span')
    tail = sorted(joined.items(),key=lambda item:item[1]['total_ns'],reverse=True)[:max(1,(len(joined)+9)//10)]
    return dict(source=str(source),terminated_source_diagnostic=cfg['terminated_diagnostic'],
                scope='native monotonic timings on original-rate replay without simulator rendering',
                nested=['add_residual overlaps state/pose/landmark scans; residual_resize is also within residual_setup',
                        'eliminate internals within eliminate','rebuild internals within rebuild'],
                marginal_calls=len(trace),joint_calls=len(joined),native_frames=len(frame_rows),
                overall=distribution(list(joined.values())),tail_size=len(tail),
                tail=distribution([r for _,r in tail]),
                slowest=[dict(source_ns=t,task_s=(t-lo)/1e9,**r) for t,r in tail[:10]])


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('replay',type=Path)
    args = p.parse_args()
    print(json.dumps(audit(args.replay.resolve()),indent=2,allow_nan=False))
