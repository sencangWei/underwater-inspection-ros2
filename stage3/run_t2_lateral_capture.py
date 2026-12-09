"""Run one isolated T2 safe-distance lateral sonar acquisition in Stonefish."""

import argparse
from hashlib import sha256
from math import isfinite, radians
import os
from pathlib import Path
import shutil
import sys
from types import ModuleType
from xml.etree import ElementTree as ET

from contour_survey_reference import CONTACTS, PHASE2, ROOT
from run_t2_revisit import PROFILE, REFERENCE_SHA, SOURCE
from t2_lateral_reference import KNOTS, RECENTER_KNOTS, SONAR_STREAM_WALL_LIMIT_S, SPAWN_YAW_DEG, TASK_SECONDS, T2_SECTOR
from t2_lateral_reference import ZERO_WRENCH_TAIL_S
from t2_sonar_approach_shadow import TRIAL_STANDOFF_M


REFERENCE = Path(__file__).with_name('t2_lateral_reference.py')


def parse_cpus(value):
    result = set()
    for part in value.split(','):
        lo, sep, hi = part.partition('-')
        lo, hi = int(lo), int(hi) if sep else int(lo)
        if not 0 <= lo <= hi < 4096:
            raise ValueError('invalid CPU range')
        result.update(range(lo, hi+1))
    return result


def check_native_cpus(parser, selection):
    if selection is not None:
        try:
            cpus = parse_cpus(selection)
        except ValueError:
            parser.error('invalid native CPU list')
        if not cpus <= os.sched_getaffinity(0) or not shutil.which('taskset'):
            parser.error('taskset and all requested CPUs must be available')


def set_spawn_yaw(scene, config):
    """Edit just the Bluerov include orientation in the frozen scene snapshot."""
    doc = ET.parse(scene)
    robots = [inc for inc in doc.findall('./include')
              if inc.find("arg[@name='vehicle_name'][@value='bluerov2']") is not None]
    if len(robots) != 1 or Path(robots[0].get('file', '')).resolve() != (config/'robot.scn').resolve():
        raise ValueError('expected the isolated Bluerov scene include')
    rpy = robots[0].find("arg[@name='rpy']")
    if rpy is None or rpy.get('value', '').split() != ['0', '0', '0']:
        raise ValueError('unexpected default Bluerov spawn orientation')
    rpy.set('value', f'0 0 {radians(SPAWN_YAW_DEG):.15g}')
    doc.write(scene, encoding='utf-8', xml_declaration=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sequence', type=int, required=True)
    ap.add_argument('--domain', type=int, default=232)
    ap.add_argument('--standoff-m', type=float, default=TRIAL_STANDOFF_M,
                    help='use a higher threshold for a simulated early-veto positive control')
    ap.add_argument('--proof-at-task-s', type=float,
                    help='only raise the veto threshold at this task time; 2 m stays armed initially')
    ap.add_argument('--native-cpus', help='optional CPU mask just for SVIn2 on this machine')
    ap.add_argument('--active-brake-proof', action='store_true',
                    help='test bounded body-velocity damping only after a simulated early veto')
    ap.add_argument('--recenter-proof', action='store_true',
                    help='apply a slow relative yaw trim while retaining the normal 2 m veto')
    args = ap.parse_args()
    check_native_cpus(ap, args.native_cpus)
    if args.domain not in range(1, 233) or args.domain in (73, 84, 217, 219, 220, 221, 225, 229, 230, 231):
        ap.error('use an unused isolated local ROS domain')
    if not 1 <= args.sequence <= 99:
        ap.error('sequence must be 1–99')
    if not isfinite(args.standoff_m) or not TRIAL_STANDOFF_M <= args.standoff_m <= 8.:
        ap.error('simulation stand-off must be between 2 and 8 m')
    if args.proof_at_task_s is not None and (not isfinite(args.proof_at_task_s)
            or not 5. <= args.proof_at_task_s <= 10. or args.standoff_m <= TRIAL_STANDOFF_M):
        ap.error('use a 5–10 s proof time with a stricter stand-off')
    if args.active_brake_proof and args.proof_at_task_s is None:
        ap.error('active-brake proof requires a simulated earlier veto')
    if args.recenter_proof and (args.proof_at_task_s is not None or args.standoff_m != TRIAL_STANDOFF_M):
        ap.error('recenter must keep the normal 2 m veto')
    out = ROOT/'evidence/phase3'/f'T2_svin2_lateral_capture_{args.sequence:02d}'
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('use a new sequence and retain old evidence')

    src = SOURCE.read_text()
    old = "    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    if src.count(old) != 1:
        raise RuntimeError('comparison runner output contract changed')
    runner = ModuleType('_stage3_t2_lateral_runner')
    runner.__file__ = str(SOURCE)
    runner.STAGE3_OUTPUT = out
    exec(compile(src.replace(old, '    out=STAGE3_OUTPUT'), str(SOURCE), 'exec'), runner.__dict__)
    snapshot_original, spawn_original = runner.config_snapshot, runner.spawn
    profile = PROFILE + ('--relative-window-frames', '24')

    def snapshot(result, options):
        if options.msis_sector_bins != T2_SECTOR:
            raise ValueError('live sonar veto and capture sector must agree')
        scene, assets, conf = snapshot_original(result, options)
        set_spawn_yaw(scene, conf)
        for file in (Path(__file__), REFERENCE, REFERENCE.with_name('contour_survey_reference.py'),
                     REFERENCE.with_name('t2_sonar_approach_shadow.py')):
            shutil.copy2(file, conf/file.name)
        if args.active_brake_proof:
            brake_file = REFERENCE.with_name('t2_active_brake.py')
            shutil.copy2(brake_file, conf/brake_file.name)
        current = sha256(runner.NATIVE.read_bytes()).hexdigest()
        (conf/'lateral-profile.txt').write_text(
            f'options_reference=T2_svin2_19\nfeedback=svin2\ntask_s={TASK_SECONDS}\n'
            f'spawn_yaw_deg={SPAWN_YAW_DEG}\nreference_right_knots_s_m={KNOTS.tolist()}\n'
            f'sonar_standoff_m={args.standoff_m}\nproof_at_task_s={args.proof_at_task_s}\n'
            f'sonar_guard_sector_bins={T2_SECTOR}\n'
            f'sonar_stream_wall_limit_s={SONAR_STREAM_WALL_LIMIT_S}\nzero_wrench_tail_s={ZERO_WRENCH_TAIL_S}\n'
            f'native_cpus={args.native_cpus}\n'
            f'active_brake_proof={args.active_brake_proof}\n'
            f'recenter_right_to_left_yaw_knots_s_deg={RECENTER_KNOTS.tolist() if args.recenter_proof else None}\n'
            f'flags={" ".join(profile)}\nreference_sha256={REFERENCE_SHA}\nrun_sha256={current}\n')
        return scene, assets, conf

    def spawn(log, processes, label, argv, env=None):
        if label == 'pilot':
            if Path(argv[1]).resolve() != (PHASE2/'pilot.py').resolve():
                raise RuntimeError('comparison runner pilot contract changed')
            argv = [argv[0], str(REFERENCE), *argv[2:]]
            env = {**(env or {}), 'STAGE3_T2_LATERAL_CAPTURE': '1', 'STAGE3_CONTOUR_SURVEY': '1',
                   'STAGE3_T2_STANDOFF_M': str(args.standoff_m),
                   'STAGE3_T2_ACTIVE_BRAKE_PROOF': '1' if args.active_brake_proof else '0',
                   'STAGE3_T2_RECENTER_PROOF': '1' if args.recenter_proof else '0',
                   'STAGE3_T2_STANDOFF_PROOF_S': ('' if args.proof_at_task_s is None
                                                 else str(args.proof_at_task_s))}
        elif label == 'svin2' and args.native_cpus is not None:
            argv = ['taskset', '-c', args.native_cpus, *argv]
        return spawn_original(log, processes, label, argv, env)

    runner.config_snapshot, runner.spawn = snapshot, spawn
    runner.TOPICS.extend('/inspection/contact/'+name for name in CONTACTS)
    sys.argv = [str(SOURCE), 'T2', 'svin2', str(args.sequence), '--domain', str(args.domain), *profile]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
