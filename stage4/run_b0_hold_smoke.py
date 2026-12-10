"""Run the free-body B0 station hold smoke in an isolated local ROS domain."""

import argparse
from contextlib import contextmanager
from hashlib import sha256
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
# Reproduce the estimator profile used for B0 #13–15 and the Stage 3 B0 capture.
SVIN2_PROFILE = ('--square-root', '--backward-rank', '--imu-noise-vectors', '--sim-imu-density')


def snapshot_extra(config, source, build_manifest, pace, pace_build):
    (config / 'station_hold_scope.txt').write_text(
        f'B0 free-body, scripted Joy, feedback={source}, not formal BR/H.\n'
        + (f'Wall-pace diagnostic: {pace:.3f}; not realtime.\n' if pace_build else 'Nominal wall pace.\n')
        + ('Truth recorded for offline evaluation only.\n' if source == 'svin2' else ''),
        encoding='utf-8',
    )
    if build_manifest is not None:
        copy2(build_manifest, config / 'svin2_build_provenance.json')
    if pace_build is not None:
        copy2(pace_build, config / 'simulator_pace_provenance.json')
    sources = ('hold_smoke_pilot.py', 'hold_smoke_topics.py', 'station_hold.py',
               'run_b0_hold_smoke.py', 'score_hold_smoke.py')
    if source == 'svin2':
        sources += ('audit_hold_smoke_truth.py',)
    if pace_build is not None:
        sources += ('build_hold_paced_sim.py',)
    for name in sources:
        copy2(HERE / name, config / name)
    for name in ('run_comparison.py', 'pilot.py'):
        copy2(PHASE2 / name, config / ('stage2_' + name))


def verified_full_qr(manifest, baseline):
    info = json.loads(manifest.read_text())
    candidate = Path(info['candidate']).resolve()
    if (info.get('passed') is not True
            or info.get('only_replaced_archive_members') != ['Map.cpp.o']
            or info.get('environment', {}).get('STAGE2_SQRT_FULL_TARGET_QR') != '1'
            or sha256(baseline.read_bytes()).hexdigest() != info.get('baseline_preserved_sha256')
            or sha256(candidate.read_bytes()).hexdigest() != info.get('candidate_sha256')):
        raise ValueError('full QR provenance does not match the built baseline and candidate')
    return candidate


def cpu_mask(value):
    try:
        result = {int(part) for part in value.split(',')}
    except ValueError as err:
        raise argparse.ArgumentTypeError('expected comma-separated CPU IDs') from err
    if not result <= os.sched_getaffinity(0):
        raise argparse.ArgumentTypeError('CPU IDs outside the current affinity mask')
    return result


@contextmanager
def placement(runner, native_cpus, aux_cpus, simulator=None):
    original = runner.spawn

    def spawn(log, jobs, label, argv, extra_env=None):
        if label == 'stonefish' and simulator is not None:
            argv = [str(simulator), *argv[1:]]
        mask = native_cpus if label == 'svin2' else aux_cpus
        if mask:
            argv = ['taskset', '--cpu-list', ','.join(map(str, sorted(mask))), *argv]
        return original(log, jobs, label, argv, extra_env)

    runner.spawn = spawn
    try:
        yield
    finally:
        runner.spawn = original


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--sequence', required=True, type=int)
    cli.add_argument('--domain', required=True, type=int)
    cli.add_argument('--feedback-source', choices=('truth', 'svin2'), default='truth')
    cli.add_argument('--svin2-full-qr-build', type=Path,
                     help='verified full-state QR build summary from Stage 3')
    cli.add_argument('--native-cpus', type=cpu_mask, help='optional SVIn2 CPU affinity')
    cli.add_argument('--aux-cpus', type=cpu_mask, help='optional disjoint affinity for remaining processes')
    cli.add_argument('--wall-pace', type=float, default=1., help='diagnostic simulated seconds per wall second')
    cli.add_argument('--paced-simulator-build', type=Path, help='required build provenance for wall pace below 1')
    args = cli.parse_args()
    if (not .5 <= args.wall_pace <= 1.
            or (args.wall_pace < 1.) != (args.paced_simulator_build is not None)):
        cli.error('wall pace below 1 requires an isolated paced simulator build')
    if ((args.native_cpus and args.feedback_source != 'svin2')
            or (args.aux_cpus and (not args.native_cpus or args.aux_cpus & args.native_cpus))):
        cli.error('CPU isolation requires explicit SVIn2 native and disjoint auxiliary placements')
    if args.svin2_full_qr_build is not None and args.feedback_source != 'svin2':
        cli.error('the QR candidate is only available for the SVIn2 feedback arm')
    sys.path.insert(0, str(PHASE2))
    import run_comparison

    source = args.feedback_source
    profile = SVIN2_PROFILE if source == 'svin2' else ()
    out = ROOT / 'evidence/phase4' / f'B0_{source}_hold_smoke_{args.sequence:02d}'
    try:
        native = (verified_full_qr(args.svin2_full_qr_build, run_comparison.NATIVE)
                  if args.svin2_full_qr_build is not None else None)
    except (OSError, ValueError, KeyError, TypeError) as error:
        cli.error(str(error))
    paced_sim = None
    if args.paced_simulator_build is not None:
        try:
            proof = json.loads(args.paced_simulator_build.read_text())
            paced_sim = Path(proof['binary']).resolve()
            baseline = run_comparison.CLOCK/'bridge-install/lib/stonefish_ros2/stonefish_simulator'
            if (sha256(paced_sim.read_bytes()).hexdigest() != proof['binary_sha256']
                    or sha256(baseline.read_bytes()).hexdigest() != proof['baseline_sha256']):
                raise ValueError('paced simulator provenance does not match the locked bridge')
        except (OSError, KeyError, ValueError, TypeError) as error:
            cli.error(str(error))
    os.environ['STAGE4_B0_HOLD_SMOKE'] = '1'
    os.environ.pop('STAGE4_SIM_WALL_PACE', None)
    if paced_sim is not None:
        os.environ['STAGE4_SIM_WALL_PACE'] = f'{args.wall_pace:.3f}'
    with placement(run_comparison, args.native_cpus, args.aux_cpus, paced_sim):
        capture_exit = run_comparison.main(
            ['B0', source, str(args.sequence), '--domain', str(args.domain), *profile],
            output_dir=out,
            pilot_script=HERE / 'hold_smoke_pilot.py',
            extra_topics=(JOY_TOPIC, *(CONTACT_PREFIX + name for name in CONTACTS)),
            snapshot_extra=lambda config: snapshot_extra(
                config, source, args.svin2_full_qr_build, args.wall_pace, args.paced_simulator_build),
            full_qr_native=native,
            wall_timeout_s=65/args.wall_pace if paced_sim is not None else None,
        )
    if capture_exit:
        return capture_exit
    try:
        if paced_sim is not None and f'STAGE4_SIM_WALL_PACE={args.wall_pace:.3f}' not in (out/'run.log').read_text():
            raise ValueError('requested wall-pace runtime proof missing')
        result = score(out, feedback_source=source)
        result['requested_sim_seconds_per_wall_second'] = args.wall_pace
    except (OSError, ValueError) as error:
        result = dict(case='B0', feedback_source=source, passed=False, error=str(error))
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
