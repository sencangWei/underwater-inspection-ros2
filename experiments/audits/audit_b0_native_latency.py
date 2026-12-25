"""Join B0 in-process latency events by immutable stereo source stamp."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re

import numpy as np


EVENT = re.compile(r'\[B0_PIPE_LATENCY_(PAIR|INGEST|DETECT|MATCH|BACKEND|PUBLISH)\] (.*)')
FIELD = re.compile(r'(\w+)=([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)')


def samples(lines, lo, hi):
    data = defaultdict(dict)
    for line in lines:
        match = EVENT.search(line)
        if not match:
            continue
        stage,text = match.groups()
        parts = {k:float(v) if k=='covariance_ms' else int(v) for k,v in FIELD.findall(text)}
        tick = parts.pop('frame_ns')
        if not lo<=tick<=hi:
            continue
        key = f'{stage}{parts["camera"]}' if stage in ('INGEST','DETECT') else stage
        if key in data[tick]:
            raise ValueError(f'duplicate {key} event at source stamp {tick}')
        data[tick][key] = parts
    return data


def metrics(data):
    completed, incompletes = [], Counter()
    all_stages = ('DETECT0','DETECT1','MATCH','BACKEND','PUBLISH')
    for tick,record in sorted(data.items()):
        missing = set(all_stages)-record.keys()
        if missing:
            incompletes.update(missing)
            continue
        left,right,match,back,pub = (record[k] for k in all_stages)
        if (any(record.get(k,{}).get('input_loss') for k in ('PAIR','INGEST0','INGEST1'))
                or not pub['full_state_callback']):
            incompletes['input_loss_or_no_full_output']+=1
            continue
        begin = min(left['dequeued_steady_ns'],right['dequeued_steady_ns'])
        detect_done = max(left['ready_steady_ns'],right['ready_steady_ns'])
        match_begin,match_done = match['dequeued_steady_ns'],match['ready_steady_ns']
        back_begin,back_done = back['dequeued_steady_ns'],back['ready_steady_ns']
        pub_begin,done = pub['dequeued_steady_ns'],pub['finished_steady_ns']
        ordered = (begin,detect_done,match_begin,match_done,back_begin,back_done,pub_begin,done)
        if begin<=0 or any(b<a for a,b in zip(ordered,ordered[1:])):
            raise ValueError(f'inconsistent steady phase order at {tick}')
        total, back_ns = (done-begin)/1e6, (back_done-back_begin)/1e6
        m = dict(source_ns=tick,worker_to_publish_ms=total,camera_workers_ms=(detect_done-begin)/1e6,
                 max_eye_detect_ms=max(left['detect_ns'],right['detect_ns'])/1e6,
                 max_eye_imu_wait_ms=max(left['imu_wait_ns'],right['imu_wait_ns'])/1e6,
                 pair_to_match_queue_ms=(match_begin-detect_done)/1e6,
                 match_ms=(match_done-match_begin)/1e6,
                 match_prior_wait_and_prep_ms=match['prior_wait_and_prep_ns']/1e6,
                 state_insertion_ms=match['state_insertion_ns']/1e6,
                 association_ms=match['association_ns']/1e6,
                 backend_queue_ms=(back_begin-match_done)/1e6,backend_ms=back_ns,
                 solve_ms=back['solve_ns']/1e6,marginal_ms=back['marginal_ns']/1e6,
                 keyframe_export_ms=back['keyframe_export_ns']/1e6,covariance_ms=back['covariance_ms'],
                 publisher_queue_ms=(pub_begin-back_done)/1e6,publish_ms=(done-pub_begin)/1e6)
        if {'INGEST0','INGEST1'} <= record.keys():
            ingested = [record[f'INGEST{k}']['enqueue_steady_ns'] for k in (0,1)]
            queues = [eye['dequeued_steady_ns']-t for eye,t in zip((left,right),ingested)]
            if min(queues)<0:
                raise ValueError(f'causal eye enqueue order failed at {tick}')
            m.update(ingest_to_publish_ms=(done-min(ingested))/1e6,
                     paired_ingest_to_publish_ms=(done-max(ingested))/1e6,
                     max_eye_ingest_queue_ms=max(queues)/1e6)
        elif 'PAIR' in record:
            if record['PAIR']['enqueue_steady_ns']>begin:
                raise ValueError(f'causal stereo enqueue order failed at {tick}')
            m['ingest_to_publish_ms'] = (done-record['PAIR']['enqueue_steady_ns'])/1e6
        completed.append(m)
    return completed,dict(incompletes)


def distribution(rows):
    if not rows:
        return {}
    fields = set().union(*(r.keys() for r in rows)) - {'source_ns'}
    return {key:dict(n=len(v),median_ms=float(np.median(v)),p95_ms=float(np.percentile(v,95)),
                     max_ms=float(max(v))) for key in sorted(fields)
            for v in ([r[key] for r in rows if key in r],)}


def audit(replay):
    metadata = json.loads((replay/'command.json').read_text())
    source = Path(metadata['source'])
    replay_result = json.loads((replay/'summary.json').read_text())
    if not replay_result['completed'] or metadata['truth_or_actuation_replayed']:
        raise ValueError('requires completed isolated estimate-only replay')
    events = [json.loads(r) for r in (source/'pilot.jsonl').read_text().splitlines()]
    lo = next(e['source_ns'] for e in events if e['event']=='task_started')
    expected_terminal = 'run_failed' if metadata.get('terminated_diagnostic') else 'task_finished'
    hi = next(e['source_ns'] for e in events if e['event']==expected_terminal)
    with (replay/'native.log').open() as log:
        data = samples(log,lo,hi)
    rows,missing = metrics(data)
    if not rows:
        raise ValueError('no complete source-stamped timing trace')
    sort_key = 'ingest_to_publish_ms' if all('ingest_to_publish_ms' in r for r in rows) else 'worker_to_publish_ms'
    tail = sorted(rows,key=lambda r:r[sort_key],reverse=True)[:max(1,(len(rows)+9)//10)]
    return dict(scope='steady-clock native spans during original-rate sensor replay; excludes live rendering and DDS intake',
                source=str(source),observed_stamps=len(data),complete_stamps=len(rows),
                terminated_source_diagnostic=bool(metadata.get('terminated_diagnostic')),
                incomplete_by_stage=missing,tail_size=len(tail),tail_sort_key=sort_key,
                task_elapsed_s=(hi-lo)/1e9,
                overall=distribution(rows),tail=distribution(tail),slowest=tail[:10])


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('replay',type=Path)
    args = cli.parse_args()
    print(json.dumps(audit(args.replay.resolve()),indent=2,allow_nan=False))
