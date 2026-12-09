"""Run the existing B0 estimator plus the isolated complementary pilot."""

import argparse
import os
from pathlib import Path
import shutil
import sys
from types import ModuleType

from contour_survey_reference import CONTACTS, PHASE2, ROOT
from contour_multiview_reference import TASK_SECONDS
from run_b0_contour_survey import PROFILE, SOURCE
from side_pillar_survey_reference import TASK_SECONDS as SIDE_PILLAR_SECONDS
from pipe_survey_reference import TASK_SECONDS as PIPE_SECONDS, install_fixture


HERE = Path(__file__).resolve().parent
REFERENCE = HERE / 'contour_multiview_reference.py'
WALL_TIMEOUT = 96


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=231)
    ap.add_argument('--sequence', type=int, default=1)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--side-pillars', action='store_true', help='record a separate B0 overlapping pillar survey')
    mode.add_argument('--cross-pipe', action='store_true', help='record a separate three-dimensional pipe fixture')
    args = ap.parse_args()
    if not 1 <= args.domain <= 232 or args.domain in (73, 84, 217, 229, 230):
        ap.error('choose an unused isolated ROS domain')
    if not 1 <= args.sequence <= 99:
        ap.error('sequence must be positive')
    stem = ('cross_pipe_survey' if args.cross_pipe else
            'side_pillar_survey' if args.side_pillars else 'multiview_survey')
    out = ROOT / f'evidence/phase3/B0_svin2_{stem}_{args.sequence:02d}'
    reference = (HERE/'pipe_survey_reference.py' if args.cross_pipe else
                 HERE/'side_pillar_survey_reference.py' if args.side_pillars else REFERENCE)
    task_s = PIPE_SECONDS if args.cross_pipe else SIDE_PILLAR_SECONDS if args.side_pillars else TASK_SECONDS
    timeout_s = 112 if args.cross_pipe else 106 if args.side_pillars else WALL_TIMEOUT
    route = ('cross-pipe multiview acquisition with an independently scripted reference' if args.cross_pipe else
             'main and side pillars from overlapping right-hand views' if args.side_pillars else
             'east to north face plus shallow and deep pressure targets')
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('survey path already used. Preserve its raw evidence.')
    src = SOURCE.read_text()
    for old, new in (
        ("    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'", '    out=STAGE3_OUTPUT'),
        ('            end=time.monotonic()+65', '            end=time.monotonic()+STAGE3_WALL_TIMEOUT'),
    ):
        if src.count(old) != 1:
            raise RuntimeError('comparison runner output or timeout contract changed')
        src = src.replace(old, new)
    runner = ModuleType('_stage3_b0_multiview')
    runner.__file__ = str(SOURCE)
    runner.__dict__.update(STAGE3_OUTPUT=out, STAGE3_WALL_TIMEOUT=timeout_s)
    exec(compile(src, str(SOURCE), 'exec'), runner.__dict__)
    spawn_original, config_original = runner.spawn, runner.config_snapshot

    def config_snapshot(result, options):
        scene, assets, conf = config_original(result, options)
        if args.cross_pipe:
            install_fixture(scene)
        filenames = {'contour_multiview_reference.py','contour_survey_reference.py',
                     'run_b0_multiview_survey.py',reference.name}
        for filename in sorted(filenames):
            shutil.copy2(HERE / filename, conf / filename)
        (conf / 'survey-profile.txt').write_text(
            f'feedback=svin2\nseconds={task_s}\nwall_timeout_s={timeout_s}\n'
            f'route={route}\nflags={" ".join(PROFILE)}\n')
        return scene, assets, conf

    def spawn(log, processes, label, cmd, env=None):
        if label == 'pilot':
            cmd = list(cmd)
            if Path(cmd[1]).resolve() != PHASE2 / 'pilot.py':
                raise RuntimeError('comparison runner pilot contract changed')
            cmd[1] = str(reference)
        return spawn_original(log, processes, label, cmd, env)

    runner.spawn, runner.config_snapshot = spawn, config_snapshot
    contacts = CONTACTS + ('pipeline',) if args.cross_pipe else CONTACTS
    runner.TOPICS += ['/inspection/contact/'+x for x in contacts]
    os.environ.update(STAGE3_CONTOUR_SURVEY='1', STAGE3_MULTIVIEW_SURVEY='1')
    if args.side_pillars:
        os.environ['STAGE3_SIDE_PILLAR_SURVEY']='1'
    if args.cross_pipe:
        os.environ['STAGE3_CROSS_PIPE_SURVEY']='1'
    sys.argv = [str(SOURCE), 'B0', 'svin2', str(args.sequence), '--domain', str(args.domain), *PROFILE]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
