"""Record the T2 #19 sensor/estimator profile over a fixed-heading return route."""

import argparse
from hashlib import sha256
from pathlib import Path
import shutil
import sys
from types import ModuleType

from contour_survey_reference import CONTACTS, PHASE2, ROOT
from t2_revisit_reference import TASK_SECONDS


SOURCE = PHASE2/'run_comparison.py'
REFERENCE = Path(__file__).with_name('t2_revisit_reference.py')
# Recorded in the Phase 2 T2_svin2_19 capture summary, for provenance only.
REFERENCE_SHA = '564f45e3c3ef57eab4884d0047f010b861c5dc44cce371f007e488667ead8d9c'
# Retain the recorded T2 #19 trial options. The installed estimator build
# may differ from the one recorded for #19, so snapshot both hashes.
PROFILE = ('--resume-bench-task', '--horizontal-marginals', '--covariance-target-qr',
           '--backward-rank', '--imu-noise-vectors', '--sim-imu-density',
           '--strict-visual-temporal', '--visual-ransac-budget-gate', '--stereo-rate-hz', '8',
           '--native-lm', '--bench-pinned-prefix', '--sim-static-bias-diagnostic',
           '--ping360-relative', 'on',
           '--msis-sector', 'turn', '--msis-beam-rate-hz', '34', '--imu-conditioned-msis',
           '--relative-sonar-only')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=232)
    ap.add_argument('--sequence', type=int, required=True)
    ap.add_argument('--trace-native', action='store_true',
                    help='enable verbose per-frame native estimator diagnostics')
    ap.add_argument('--history-frames', type=int, choices=(20, 24), default=20,
                    help='24 is the delayed-factor comparison candidate, not a validated flight setting')
    args = ap.parse_args()
    if args.domain not in range(1, 233) or args.domain in (73, 84, 217, 219, 225, 229, 230, 231):
        ap.error('use an unused isolated local ROS domain')
    if not 1 <= args.sequence <= 99:
        ap.error('sequence must be 1–99')
    out = ROOT/'evidence/phase3'/f'T2_svin2_revisit_{args.sequence:02d}'
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('use a new sequence and retain old evidence')
    src = SOURCE.read_text()
    old = "    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    if src.count(old) != 1:
        raise RuntimeError('comparison runner output contract changed')
    runner = ModuleType('_stage3_t2_revisit_runner')
    runner.__file__ = str(SOURCE)
    runner.STAGE3_OUTPUT = out
    exec(compile(src.replace(old, '    out=STAGE3_OUTPUT'), str(SOURCE), 'exec'), runner.__dict__)
    snapshot_original, spawn_original = runner.config_snapshot, runner.spawn
    profile = (PROFILE + ('--relative-window-frames', str(args.history_frames))
               + (('--trace-native',) if args.trace_native else ()))

    def snapshot(result, options):
        scene, assets, conf = snapshot_original(result, options)
        for path in (REFERENCE, Path(__file__), REFERENCE.with_name('contour_survey_reference.py')):
            shutil.copy2(path, conf/path.name)
        current = sha256(runner.NATIVE.read_bytes()).hexdigest()
        (conf/'revisit-profile.txt').write_text(
            f'options_reference=T2_svin2_19\nfeedback=svin2\ntask_s={TASK_SECONDS}\n'
            f'flags={" ".join(profile)}\nreference_sha256={REFERENCE_SHA}\nrun_sha256={current}\n')
        return scene, assets, conf

    def spawn(log, processes, label, argv, env=None):
        if label == 'pilot':
            if Path(argv[1]).resolve() != (PHASE2/'pilot.py').resolve():
                raise RuntimeError('comparison runner pilot contract changed')
            argv = [argv[0], REFERENCE, *argv[2:]]
            env = {**(env or {}), 'STAGE3_T2_REVISIT': '1', 'STAGE3_CONTOUR_SURVEY': '1'}
        return spawn_original(log, processes, label, argv, env)

    runner.config_snapshot, runner.spawn = snapshot, spawn
    runner.TOPICS.extend('/inspection/contact/'+name for name in CONTACTS)
    sys.argv = [str(SOURCE), 'T2', 'svin2', str(args.sequence), '--domain', str(args.domain), *profile]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
