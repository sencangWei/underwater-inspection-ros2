"""Audit the causal T5 assist and preserve the feedback/physical metrics boundary."""

import argparse
from collections import Counter
import itertools
import json
from pathlib import Path


def summarize(run):
    manifest=json.loads((run/'summary.json').read_text())
    if (manifest['case']!='T5' or manifest['feedback_source']!='truth'
            or manifest['physics_only'] is not True or manifest['capture_complete'] is not True):
        raise ValueError('expected a sealed T5 truth-control diagnostic')
    events=[json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    start=next(r['source_ns'] for r in events if r['event']=='task_started')
    samples=[r for r in events if r['event']=='hold_sample']
    affected=[r for r in samples if r.get('applied_dob_active') is True]
    ages=[r['source_ns']-r['pose_stamp_ns'] for r in affected]
    if any(r['mode'] not in ('return','hold') or r['translation_permitted'] is not True
           or r['lock_stamp_ns'] is None or r['applied_dob_status'] not in ('updated','unchanged')
           for r in affected) or any(age<0 or age>40_000_000 for age in ages):
        raise ValueError('DOB escaped the admitted-motion or mode boundary')
    modes=[]
    for mode,group in itertools.groupby(samples,key=lambda r:r['mode']):
        rows=list(group)
        modes.append(dict(mode=mode,start_s=(rows[0]['source_ns']-start)/1e9,
                          end_s=(rows[-1]['source_ns']-start)/1e9,
                          continuous_s=(rows[-1]['source_ns']-rows[0]['source_ns'])/1e9))
    hold=[r for r in samples if r['mode']=='hold']
    return dict(run=run.name,mode_timing=modes,feedback_source='truth',
                capture_complete=True,completed=manifest['completed'],
                observer_status=dict(Counter(r.get('applied_dob_status','disabled') for r in samples)),
                dob_active_samples=len(affected),max_dob_motion_age_ns=max(ages,default=None),
                hold_samples=len(hold),dob_active_hold_samples=sum(r.get('applied_dob_active') is True for r in hold))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path,nargs='+')
    cli.add_argument('--out',type=Path,required=True)
    args=cli.parse_args()
    with args.out.open('x') as target:
        json.dump([summarize(run) for run in args.run],target,indent=2,allow_nan=False)
        target.write('\n')
