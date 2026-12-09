"""Hold the T2 fixture and compare CPU placement without changing estimation."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
import sys
from types import ModuleType

from contour_survey_reference import PHASE2, ROOT
from run_t2_lateral_capture import check_native_cpus, parse_cpus, set_spawn_yaw, T2_SECTOR
from run_t2_revisit import PROFILE, REFERENCE_SHA, SOURCE


REFERENCE = Path(__file__).with_name('t2_held_probe.py')


def held_source(src):
    old = "    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'"
    start = "            if args.bench_pinned_prefix:\n                release="
    end = "            if not summary['completed']:"
    if src.count(old) != 1 or src.count(start) != 1 or src.count(end) != 1:
        raise RuntimeError('comparison runner contracts changed')
    a, b = src.index(start), src.index(end)
    return src.replace(src[a:b], r"""            if args.bench_pinned_prefix:
                hold=next((x['source_ns'] for x in events if x['event']=='support_retained'),None)
                stamps=[int(m) for m in re.findall(r'\[STAGE2_BENCH_FIXTURE\] source_ns=(\d+)',
                                                    (out/'run.log').read_text())]
                no_release=not any(x['event']=='support_release_requested' for x in events)
                summary['bench_pin_source_audit']=dict(constrained_frames=len(stamps),
                    last_constrained_ns=max(stamps,default=None), kept_supported=no_release,
                    strictly_before_held_end=bool(stamps and hold and max(stamps)<hold))
                if not no_release or not summary['bench_pin_source_audit']['strictly_before_held_end']:
                    summary['completed']=False
                    raise RuntimeError('held fixture source proof missing')
""").replace(old, '    out=STAGE3_OUTPUT')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sequence', type=int, required=True)
    ap.add_argument('--domain', type=int, default=232)
    ap.add_argument('--native-cpus', help='optional CPU mask just for the SVIn2 process')
    ap.add_argument('--aux-cpus', help='optional disjoint CPU mask for other run subprocesses')
    args = ap.parse_args()
    if args.domain not in (226, 227, 232) or not 1 <= args.sequence <= 99:
        ap.error('use an isolated probe domain and a new sequence 1–99')
    check_native_cpus(ap, args.native_cpus)
    check_native_cpus(ap, args.aux_cpus)
    if args.aux_cpus is not None and (args.native_cpus is None
            or parse_cpus(args.native_cpus) & parse_cpus(args.aux_cpus)):
        ap.error('request disjoint SVIn2 and auxiliary CPU masks')
    out = ROOT/'evidence/phase3'/f'T2_svin2_held_probe_{args.sequence:02d}'
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('use a new sequence; retain prior evidence')
    runner = ModuleType('_stage3_t2_held_runner')
    runner.__file__ = str(SOURCE)
    runner.STAGE3_OUTPUT = out
    exec(compile(held_source(SOURCE.read_text()), str(SOURCE), 'exec'), runner.__dict__)
    snapshot_original, spawn_original = runner.config_snapshot, runner.spawn
    profile = PROFILE + ('--relative-window-frames', '24')

    def snapshot(result, opts):
        if opts.msis_sector_bins != T2_SECTOR:
            raise ValueError('expected unchanged narrow T2 lateral capture sector')
        scene, assets, cfg = snapshot_original(result, opts)
        set_spawn_yaw(scene, cfg)
        for file in (REFERENCE, Path(__file__)):
            shutil.copy2(file, cfg/file.name)
        (cfg/'held-profile.json').write_text(json.dumps(dict(
            feedback='svin2', fixture='never released', native_cpus=args.native_cpus,
            aux_cpus=args.aux_cpus,
            options_reference_sha256=REFERENCE_SHA,
            native_sha256=sha256(runner.NATIVE.read_bytes()).hexdigest(), flags=profile), indent=2)+'\n')
        return scene, assets, cfg

    def spawn(log, processes, label, argv, env=None):
        if label == 'pilot':
            if Path(argv[1]).resolve() != (PHASE2/'pilot.py').resolve():
                raise RuntimeError('unexpected original pilot')
            argv = [argv[0], str(REFERENCE), *argv[2:]]
            env = {**(env or {}), 'STAGE3_T2_HELD_PROBE': '1'}
        cpus = args.native_cpus if label == 'svin2' else args.aux_cpus
        if cpus is not None:
            argv = ['taskset', '-c', cpus, *argv]
        return spawn_original(log, processes, label, argv, env)

    runner.config_snapshot, runner.spawn = snapshot, spawn
    sys.argv = [str(SOURCE), 'T2', 'svin2', str(args.sequence), '--domain', str(args.domain), *profile]
    return runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
