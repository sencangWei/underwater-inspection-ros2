"""Score sealed B1/T5 already-flowing truth comparisons without replaying commands."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage4', _ROOT / 'experiments' / 'audits'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
import json
from math import dist
from pathlib import Path

from audit_hold_smoke_truth import JOY_TOPIC, TRUTH, bag_streams, physical_metrics, read_jsonl
from run_b0_hold_smoke import pre_release_flow_metrics


def audit(run):
    summary = json.loads((run/'summary.json').read_text())
    profile = json.loads((run/'config_snapshot/hold_physics.json').read_text())
    if (summary.get('case') not in ('B1','T5') or summary.get('case')!=profile.get('case')
            or summary.get('feedback_source')!='truth' or summary.get('physics_only') is not True
            or summary.get('capture_complete') is not True or profile.get('current_after_hold') is not None):
        raise ValueError('requires a sealed already-flowing B1/T5 physics-only truth comparison')
    rows = read_jsonl(run/'pilot.jsonl')
    samples = [r for r in rows if r['event']=='hold_sample']
    if any(r['feedback_source']!='truth' for r in samples):
        raise ValueError('unexpected feedback used by control')
    streams = bag_streams(run/'raw')
    physical = physical_metrics(samples,streams[TRUTH],streams[JOY_TOPIC])
    starts = [j for j,(prev,next_) in enumerate(zip(samples,samples[1:]),1)
              if prev['mode']=='brake' and next_['mode']=='return']
    transitions = [dict(source_ns=samples[j]['source_ns'],
                        prior_sway_force_n=samples[j-1]['wrench_frd'][1],
                        first_return_sway_force_n=samples[j]['wrench_frd'][1],
                        first_return_sway_reference_mps=samples[j]['velocity_reference_body_mps'][1]) for j in starts]
    locked = [r for r in samples if r.get('lock_ne_m') is not None]
    return dict(run=run.name,case=summary['case'],feedback_source='truth',
                truth_use='explicit control comparison and independent bag motion audit',
                terminal_completed=summary.get('completed') is True,
                carry_crossflow_integral=profile.get('carry_crossflow_integral') is True,
                carry_crossflow_return=profile.get('carry_crossflow_return') is True,
                flow=pre_release_flow_metrics(rows),physical=physical,
                brake_to_return_transitions=transitions,
                final_control_mode=samples[-1]['mode'] if samples else None,
                final_control_error_m=dist(locked[-1]['ne_m'],locked[-1]['lock_ne_m']) if locked else None,
                hold_sample_count=sum(r['mode']=='hold' for r in samples))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    with args.out.open('x') as out:
        json.dump(report,out,indent=2,allow_nan=False)
        out.write('\n')
