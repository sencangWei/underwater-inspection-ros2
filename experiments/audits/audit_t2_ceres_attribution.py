"""Check real Ceres ownership, tangent Jacobians and window timing for streamed acoustic factors."""

import argparse
import json
from math import hypot, isfinite
from pathlib import Path


MARKER = '[STAGE2_RELATIVE_XY_CERES] '
KEY = ('reference_ns', 'moving_ns', 'frame_ns')
NS = 1_000_000_000


def flags(fields, key, cast):
    values = [cast(v) for v in fields[key].split(',')]
    if len(values) != 4 or not all(map(isfinite, values)):
        raise ValueError(f'expected four finite block values for {key}')
    return values


def audit(lines, decisions):
    expected = {tuple(row[k] for k in KEY) for row in decisions if row['decision'] == 'FACTOR'}
    records = {}
    for line in lines:
        if MARKER not in line:
            continue
        fields = dict(v.split('=', 1) for v in line.split(MARKER, 1)[1].split())
        identity = tuple(int(fields[k]) for k in KEY)
        if identity not in expected:
            continue
        phase = fields['phase']
        seen = records.setdefault(identity, {})
        if phase not in ('pre','post') or phase in seen:
            raise ValueError(f'unexpected duplicate or phase {phase} for {identity}')
        norms = flags(fields, 'jac_xy_norm', float)
        flags_have = flags(fields, 'has', int)
        flags_constant = flags(fields, 'constant', int)
        tangent = flags(fields, 'tangent_dim', int)
        oldest = int(fields['oldest_imu_ns'])
        available, ref, mov, frame = int(fields['available_ns']), *identity
        data = dict(zip(KEY, identity), phase=phase, oldest_imu_ns=oldest,
                    reference_window_slack_s=(ref-oldest)/NS, active_imu_count=int(fields['active_imu_count']),
                    registered=fields['residual_is_in_problem']=='1', evaluates=fields['evaluate_ok']=='1',
                    has=flags_have, constant=flags_constant, tangent_dim=tangent,
                    solver_xy_block_norms=norms, native_xy_block_norms=flags(fields, 'native_xy_norm', float),
                    both_anchors_xy_nonzero=(any(x>0. for x in norms[:2]) and any(x>0. for x in norms[2:])),
                    all_blocks_variable=(flags_have == [1]*4 and flags_constant == [0]*4 and tangent == [6]*4),
                    causal_window=(0 < oldest <= ref < mov <= available <= frame))
        if fields['native_evaluate_ok']=='1':
            r = [float(fields[f'unweighted_error_{k}_m']) for k in ('x','y')]
            if not all(map(isfinite,r)):
                raise ValueError('nonfinite native residual')
            data['error_m'] = r
            data['error_norm_m'] = hypot(*r)
        if phase == 'post':
            data['solve'] = {k: int(fields[k]) for k in ('good','bad','termination')}
            data['solve'].update({k: float(fields[k]) for k in ('solve_initial','solve_final')})
        seen[phase] = data
    if set(records) != expected or any(set(d) != {'pre','post'} for d in records.values()):
        raise ValueError('missing paired Ceres evidence for an attached task factor')
    paired = [records[i] for i in sorted(records)]
    probes = [r for d in paired for r in d.values()]
    return dict(attached=len(paired), rejected=sum(d['decision']=='REJECT' for d in decisions),
                all_live_both_ends=(all(r['registered'] and r['evaluates'] and r['all_blocks_variable']
                                     and r['both_anchors_xy_nonzero'] and r['causal_window'] for r in probes)
                                    if probes else None),
                smallest_reference_slack_s=min((r['reference_window_slack_s'] for r in probes), default=None),
                probes=paired)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    summary = json.loads((args.run/'summary.json').read_text())
    if not summary['experiment_graph_attribution'] or not summary['passed']:
        parser.error('expected a completed native graph audit run')
    with (args.run/'node.log').open() as lines:
        result = audit(lines, summary['native_task_decisions'])
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
