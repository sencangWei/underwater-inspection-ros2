"""Use Phase 2 B0 #15's live capture stack with an isolated survey pilot."""

import argparse
import os
from pathlib import Path
import shutil
import sys
from types import ModuleType

from contour_survey_reference import CONTACTS, PHASE2, ROOT, TASK_SECONDS

SOURCE = PHASE2 / 'run_comparison.py'
OUT = ROOT / 'evidence/phase3/B0_svin2_contour_survey_01'
REFERENCE = ROOT / 'stage3/contour_survey_reference.py'
PROFILE = ('--square-root', '--backward-rank', '--imu-noise-vectors',
           '--sim-imu-density', '--resume-bench-task')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=230)
    args = ap.parse_args()
    if not 1 <= args.domain <= 232 or args.domain in (73, 84, 217, 229):
        ap.error('choose an unused isolated ROS domain')
    if OUT.exists() or OUT.with_name(OUT.name+'_failed').exists():
        ap.error('survey path already used. Preserve its existing raw evidence.')
    runner_source = SOURCE.read_text()
    start = "    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    if runner_source.count(start) != 1:
        raise RuntimeError('comparison runner output contract changed')
    runner = ModuleType('_stage3_b0_comparison')
    runner.__file__ = str(SOURCE)
    runner.__dict__['STAGE3_OUTPUT'] = OUT
    exec(compile(runner_source.replace(start, '    out=STAGE3_OUTPUT'), str(SOURCE), 'exec'), runner.__dict__)
    spawn_original = runner.spawn
    config_original = runner.config_snapshot

    def config_snapshot(out, options):
        scene, assets, conf = config_original(out, options)
        shutil.copy2(REFERENCE, conf / 'contour_survey_reference.py')
        shutil.copy2(Path(__file__), conf / 'run_b0_contour_survey.py')
        (conf / 'survey-profile.txt').write_text(
            f'feedback=svin2\nseconds={TASK_SECONDS}\nroute=survey contour reference\nflags={" ".join(PROFILE)}\n')
        return scene, assets, conf

    def spawn(log, processes, label, cmd, env=None):
        if label == 'pilot':
            cmd = list(cmd)
            if Path(cmd[1]).resolve() != PHASE2 / 'pilot.py':
                raise RuntimeError('comparison runner pilot contract changed')
            cmd[1] = str(REFERENCE)
        return spawn_original(log, processes, label, cmd, env)

    runner.spawn = spawn
    runner.config_snapshot = config_snapshot
    runner.TOPICS += ['/inspection/contact/'+x for x in CONTACTS]
    os.environ['STAGE3_CONTOUR_SURVEY'] = '1'
    sys.argv = [str(SOURCE), 'B0', 'svin2', '1', '--domain', str(args.domain), *PROFILE]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
