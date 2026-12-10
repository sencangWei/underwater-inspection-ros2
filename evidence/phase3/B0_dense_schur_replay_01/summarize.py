"""Compare the two archived runs on common, exact optimized source stamps."""

from pathlib import Path
import json
import re

import numpy as np

from audit_b0_native_equivalence import compare_states
from audit_b0_native_latency import metrics, samples

PATH = Path(__file__).resolve().parent
SOLVE = re.compile(r'\[STAGE2_VIO_SOLVE\] (?P<fields>.+?) message=')
ARMS = ('SPARSE_SCHUR','DENSE_SCHUR')
KEYS = ('linear_solver_ms','jacobian_ms','ceres_total_ms','solve_ms','backend_ms','worker_to_publish_ms')


def read(arm):
    folder = PATH/arm
    proof = json.loads((folder/'summary.json').read_text())
    if proof.get('completed') is not True:
        raise ValueError(f'{arm} failed to complete')
    lines = (folder/'native.log').read_text().splitlines()
    native, missing = metrics(samples(lines,0,2**64-1))
    native = {row['source_ns']:row for row in native}
    solve = {}
    for line in lines:
        if match := SOLVE.search(line):
            fields = dict(x.split('=',1) for x in match['fields'].split())
            t = int(fields.pop('frame_ns'))
            if t in solve or fields['solver_given'] != arm or fields['solver_used'] != arm:
                raise ValueError(f'{arm} ambiguous trace or Ceres used another solver at {t}')
            solve[t] = fields
    rows = {t:{**solve[t],**native[t]} for t in native.keys()&solve.keys()}
    pose, quality = (
        {row['source_ns']:row for row in map(json.loads,(folder/f).read_text().splitlines())}
        for f in ('native-state.jsonl','native-quality.jsonl')
    )
    return rows, pose, quality, dict(trace_stamps=len(solve),complete=len(rows),incomplete_by_stage=missing)


def stat(values):
    return dict(n=len(values),median=float(np.median(values)),p95=float(np.percentile(values,95)),
                maximum=float(np.max(values)))


a, pa, qa, ca = read(ARMS[0])
b, pb, qb, cb = read(ARMS[1])
common = sorted(a.keys()&b.keys())
if not common:
    raise ValueError('no common native timing source stamps')
paired = {}
for key in KEYS:
    x,y = [np.array([float(rows[t][key]) for t in common]) for rows in (a,b)]
    paired[key] = {ARMS[0]:stat(x), ARMS[1]:stat(y), 'dense_minus_sparse':stat(y-x)}
output = dict(scope='same B0 #18 480p sensor-only source replay twice at 1x, no controller or truth',
              common_stamps=len(common),counts={ARMS[0]:ca,ARMS[1]:cb},paired_ms=paired,
              same_residual_sample_count=sum(a[t]['residuals']==b[t]['residuals'] for t in common),
              pose=compare_states(pa,pb,qa,qb))
(PATH/'comparison.json').write_text(json.dumps(output,indent=2)+'\n')
