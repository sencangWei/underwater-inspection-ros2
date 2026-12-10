"""Run the free-body B0 truth control smoke in an isolated local ROS domain."""

import argparse
import json
import os
from pathlib import Path
from shutil import copy2
import sys

from hold_smoke_topics import CONTACTS, CONTACT_PREFIX, JOY_TOPIC
from score_hold_smoke import score

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PHASE2 = ROOT / 'evidence/phase2/stage2-acceptance-20261208'


def snapshot_extra(config):
    (config / 'station_hold_scope.txt').write_text(
        'B0 free-body, scripted Joy, truth control comparison, not formal BR/H.\n',
        encoding='utf-8',
    )
    sources = ('hold_smoke_pilot.py', 'hold_smoke_topics.py', 'station_hold.py',
               'run_b0_hold_smoke.py', 'score_hold_smoke.py')
    for name in sources:
        copy2(HERE / name, config / name)
    for name in ('run_comparison.py', 'pilot.py'):
        copy2(PHASE2 / name, config / ('stage2_' + name))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--sequence', required=True, type=int)
    cli.add_argument('--domain', required=True, type=int)
    args = cli.parse_args()
    sys.path.insert(0, str(PHASE2))
    import run_comparison

    out = ROOT / 'evidence/phase4' / f'B0_truth_hold_smoke_{args.sequence:02d}'
    os.environ['STAGE4_B0_HOLD_SMOKE'] = '1'
    capture_exit = run_comparison.main(
        ['B0', 'truth', str(args.sequence), '--domain', str(args.domain)],
        output_dir=out,
        pilot_script=HERE / 'hold_smoke_pilot.py',
        extra_topics=(JOY_TOPIC, *(CONTACT_PREFIX + name for name in CONTACTS)),
        snapshot_extra=snapshot_extra,
    )
    if capture_exit:
        return capture_exit
    try:
        result = score(out)
    except (OSError, ValueError) as error:
        result = dict(case='B0', feedback_source='truth', passed=False, error=str(error))
    with (out / 'hold_score.json').open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    if not result['passed']:
        failed = out.with_name(out.name + '_failed')
        out.rename(failed)
        print(failed, flush=True)
    return int(not result['passed'])


if __name__ == '__main__':
    raise SystemExit(main())
