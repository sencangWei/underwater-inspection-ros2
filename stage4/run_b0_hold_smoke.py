"""Run a free-body station hold smoke in an isolated local ROS domain."""

import argparse
import ast
from contextlib import contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
import re
from shutil import copy2
import sys
from xml.etree import ElementTree as ET

from build_hold_thrust_clock import (BASELINE as THRUST_BASELINE,
                                     LIBRARY as THRUST_LIBRARY, MARKER as THRUST_MARKER)
from hold_smoke_topics import CONTACTS, CONTACT_PREFIX, JOY_TOPIC
from score_hold_smoke import score

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PHASE2 = ROOT / 'evidence/phase2/stage2-acceptance-20261208'
RENDER_PROFILES = {
    'baseline': {},
    'separate-stereo-sonar': {'STAGE1_MSIS_STEREO_COSCHEDULE': '0'},
    'stereo-first': {'STAGE4_STEREO_FIRST': '1'},
    'spectrum-on-draw': {'STAGE4_OCEAN_SPECTRUM_ON_DRAW': '1'},
    'spectrum-optical-only': {'STAGE4_OCEAN_SPECTRUM_OPTICAL_ONLY': '1'},
}
# Reproduce the estimator profile used for B0 #13–15 and the Stage 3 B0 capture.
SVIN2_PROFILE = ('--square-root', '--backward-rank', '--imu-noise-vectors', '--sim-imu-density')
STEREO_RASTERS = {360: (480,360), 480: (640,480), 720: (1280,720)}
BASE_STEREO = STEREO_RASTERS[480]


def scale_intrinsics(text, height, *, estimator_resize=False):
    """Resize the virtual cameras or let the native subscriber resize each image."""
    raster = STEREO_RASTERS[height]
    width_scale = raster[0] / BASE_STEREO[0]
    height_scale = raster[1] / BASE_STEREO[1]
    # VioParametersReader scales focal length and principal point internally.
    # Its image_dimension is already expected in the processed raster size.
    fields = dict(image_dimension=lambda _: list(raster))
    if not estimator_resize:
        # Stonefish keeps the horizontal FOV and square pixels. A 16:9
        # raster widens in pixel count without independently stretching fy.
        fields.update(focal_length=lambda v: [n*width_scale for n in v],
                      principal_point=lambda v: [v[0]*width_scale,v[1]*height_scale])
    for name, transform in fields.items():
        def scaled(match):
            values = ast.literal_eval(match[2])
            if len(values) != 2 or (name == 'image_dimension' and tuple(values) != BASE_STEREO):
                raise ValueError('expected the locked B0 stereo calibration')
            return match[1]+json.dumps(transform(values))
        text,count = re.subn(rf'^(\s*{name}:\s*)(\[[^\n]+\])', scaled, text, flags=re.MULTILINE)
        if count != 2:
            raise ValueError(f'two frozen B0 camera rows required for {name}')
    if estimator_resize:
        if width_scale != height_scale:
            raise ValueError('the native resize accepts one isotropic factor')
        text,count = re.subn(r'^resizeFactor: 1\.0$', f'resizeFactor: {width_scale}',
                             text,flags=re.MULTILINE)
        if count != 1:
            raise ValueError('expected native input resize of 1.0 before the diagnostic')
    return text


def apply_stereo_raster(config, height):
    robot = config/'robot.scn'
    model = ET.parse(robot)
    for name in ('camera_left','camera_right'):
        sensor = model.find(f'.//sensor[@name="{name}"]')
        specs = sensor.find('specs') if sensor is not None else None
        if specs is None or (specs.get('resolution_x'),specs.get('resolution_y')) != ('640','480'):
            raise ValueError('expected the locked 640 by 480 virtual camera')
        width,height_px = STEREO_RASTERS[height]
        specs.set('resolution_x',str(width))
        specs.set('resolution_y',str(height_px))
    application = config/'svin2-application.yaml'
    revised = scale_intrinsics(application.read_text(),height)
    model.write(robot,encoding='utf-8',xml_declaration=True)
    application.write_text(revised)


def snapshot_extra(config, source, build_manifest, pace, pace_build, render_config, probes, *, case='B0'):
    headless = render_config.get('physics_only', False)
    (config / 'station_hold_scope.txt').write_text(
        f'{case} free-body, scripted Joy, feedback={source}, not formal BR/H.\n'
        + (f'Wall-pace diagnostic: {pace:.3f}; not realtime.\n' if pace_build else 'Nominal wall pace.\n')
        + ('Physics-only truth lane; camera and MSIS disabled.\n' if headless else '')
        + ('Truth recorded for offline evaluation only.\n' if source == 'svin2' else ''),
        encoding='utf-8',
    )
    (config/'render_lane.json').write_text(json.dumps(render_config, indent=2)+'\n')
    if headless:
        (config/'hold_physics.json').write_text(json.dumps({
            'case': case, 'fixture_east_limit_m': 1.0 if case == 'B1' else .32,
            'fixture_spawn_world_ne_m': [-5.15, 0.],
            'joy_source': 'scripted', 'nominal_surge_mps': .30, 'formal_br_h': False,
        }, indent=2)+'\n')
    for key,provenance in probes.items():
        copy2(provenance,config/f'{key}_provenance.json')
    if headless:
        condition = config/'condition.yaml'
        revised, count = re.subn(r'^camera_profile: 480p$', 'camera_profile: disabled_physics_probe',
                                 condition.read_text(), flags=re.MULTILINE)
        if count != 1:
            raise ValueError('expected the known virtual camera profile before disabling it')
        condition.write_text(revised)
    elif render_config['camera_height'] != 480:
        apply_stereo_raster(config,render_config['camera_height'])
        condition = config/'condition.yaml'
        raster_profile = '720p' if render_config['camera_height'] == 720 else '360p_diagnostic'
        revised,count = re.subn(r'^camera_profile: 480p$', f'camera_profile: {raster_profile}',
                                condition.read_text(),flags=re.MULTILINE)
        if count != 1:
            raise ValueError('expected the locked nominal B0 camera profile in the condition snapshot')
        condition.write_text(revised)
    if render_config['estimator_image_height'] != render_config['camera_height']:
        application = config/'svin2-application.yaml'
        application.write_text(scale_intrinsics(application.read_text(),
                               render_config['estimator_image_height'],estimator_resize=True))
    if render_config['camera_height'] == 720 and not re.search(
            r'^resizeFactor: 1\.0$',(config/'svin2-application.yaml').read_text(),flags=re.MULTILINE):
        raise ValueError('native 720p control requires resizeFactor=1.0')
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
    if 'thrust_clock' in probes:
        sources += ('build_hold_thrust_clock.py',)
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


def verified_thrust_clock(manifest, baseline=THRUST_BASELINE):
    info = json.loads(manifest.read_text())
    library = Path(info['library']).resolve()
    if (info.get('runtime_marker') != THRUST_MARKER or library.name != THRUST_LIBRARY
            or sha256(baseline.read_bytes()).hexdigest() != info.get('baseline_library_sha256')
            or sha256(library.read_bytes()).hexdigest() != info.get('library_sha256')):
        raise ValueError('thrust-clock provenance does not match the frozen bridge and candidate')
    return library


def cpu_mask(value):
    try:
        result = {int(part) for part in value.split(',')}
    except ValueError as err:
        raise argparse.ArgumentTypeError('expected comma-separated CPU IDs') from err
    if not result <= os.sched_getaffinity(0):
        raise argparse.ArgumentTypeError('CPU IDs outside the current affinity mask')
    return result


@contextmanager
def placement(runner, native_cpus, aux_cpus, simulator=None, render_env=None, dispatch=False,
              native_trace=False, proportional_brake=False, limit_brake_integral=False,
              trace_visual_support=False):
    original = runner.spawn

    def spawn(log, jobs, label, argv, extra_env=None):
        if label == 'stonefish':
            if simulator is not None:
                argv = [str(simulator), *argv[1:]]
            extra_env = {**(extra_env or {}), **(render_env or {})}
        if label == 'router' and dispatch:
            argv = [*argv, '--dispatch-on-pair']
        if label == 'svin2' and native_trace:
            extra_env = {**(extra_env or {}), 'STAGE2_B0_PIPE_LATENCY_TRACE':'1'}
        if label == 'svin2' and trace_visual_support:
            extra_env = {**(extra_env or {}), 'STAGE2_VIO_STATE_TRACE':'1'}
        if label == 'pilot':
            extra_env = {**(extra_env or {}), 'STAGE4_PROPORTIONAL_BRAKE': str(int(proportional_brake)),
                         'STAGE4_LIMIT_BRAKE_INTEGRAL': str(int(limit_brake_integral))}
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
    cli.add_argument('--physics-only', action='store_true',
                     help='no OpenGL or optical/sonar sensors, truth control probe only')
    cli.add_argument('--case', choices=('B0','B1'), default='B0')
    cli.add_argument('--thrust-clock-build', type=Path, help='isolated physics-only bridge stamp probe provenance')
    cli.add_argument('--svin2-full-qr-build', type=Path,
                     help='verified full-state QR build summary from Stage 3')
    cli.add_argument('--svin2-native-timing-build', type=Path,
                     help='Stage 3 instrumented derivative of the verified full QR build')
    cli.add_argument('--native-cpus', type=cpu_mask, help='optional SVIn2 CPU affinity')
    cli.add_argument('--aux-cpus', type=cpu_mask, help='optional disjoint affinity for remaining processes')
    cli.add_argument('--render-profile', choices=RENDER_PROFILES, default='baseline')
    cli.add_argument('--render-core-probe', type=Path, help='build provenance of an isolated Stonefish core')
    cli.add_argument('--omit-stereo-gpu-trace', action='store_true',
                     help='compare a render probe with per-eye logging disabled')
    cli.add_argument('--stereo-poll-build', type=Path, help='build provenance of an isolated stereo poll bridge')
    cli.add_argument('--stereo-poll-hz', type=int, choices=(0, 120, 240), default=240,
                     help='zero keeps only the normal per-render poll')
    cli.add_argument('--render-tick-hz', type=int, choices=(40,50,60),
                     help='optional full render wall cadence, requires the bridge probe')
    cli.add_argument('--dispatch-on-pair', action='store_true', help='optional SVIn2 fast exact-pair router')
    brake = cli.add_mutually_exclusive_group()
    brake.add_argument('--proportional-brake', action='store_true',
                       help='isolated comparison with proportional horizontal braking')
    brake.add_argument('--limit-brake-integral', action='store_true',
                       help='isolated near-zero PI force guard')
    cli.add_argument('--camera-height', type=int, choices=STEREO_RASTERS, default=480,
                     help='raw virtual stereo mode, preserving horizontal field of view and source rates')
    cli.add_argument('--estimator-image-height', type=int, choices=(360,480),
                     help='optional internal SVIn2 resize, preserving the raw stereo raster')
    cli.add_argument('--trace-visual-support', action='store_true',
                     help='record native per-eye feature and initialized-landmark observations')
    cli.add_argument('--wall-pace', type=float, default=1., help='diagnostic simulated seconds per wall second')
    cli.add_argument('--paced-simulator-build', type=Path, help='required build provenance for wall pace below 1')
    cli.add_argument('--wall-timeout-s', type=int, default=None,
                     help='outer process watchdog, including graphics initialization, without changing source-time gates')
    args = cli.parse_args()
    if args.wall_timeout_s is not None and not 65 <= args.wall_timeout_s <= 300:
        cli.error('outer wall timeout must be in [65, 300] seconds')
    if args.case == 'B1' and not args.physics_only:
        cli.error('B1 currently supports only the isolated physics-only probe')
    if args.thrust_clock_build is not None and not args.physics_only:
        cli.error('thrust-clock probe is isolated to the physics-only truth arm')
    if args.physics_only and (args.feedback_source != 'truth' or args.camera_height != 480
                              or args.render_profile != 'baseline' or args.render_core_probe is not None
                              or args.stereo_poll_build is not None or args.paced_simulator_build is not None):
        cli.error('physics-only requires truth feedback, without cameras, render probes or wall pacing')
    if args.trace_visual_support and args.feedback_source != 'svin2':
        cli.error('visual-support trace requires SVIn2')
    if (args.estimator_image_height is not None
            and (args.feedback_source != 'svin2' or args.camera_height != 480)):
        cli.error('internal estimator resize is the separate 480p raw stereo experiment')
    if (not .5 <= args.wall_pace <= 1.
            or (args.wall_pace < 1.) != (args.paced_simulator_build is not None)):
        cli.error('wall pace below 1 requires an isolated paced simulator build')
    if ((args.native_cpus and args.feedback_source != 'svin2')
            or (args.aux_cpus and (not args.native_cpus or args.aux_cpus & args.native_cpus))):
        cli.error('CPU isolation requires explicit SVIn2 native and disjoint auxiliary placements')
    if args.dispatch_on_pair and args.feedback_source != 'svin2':
        cli.error('exact-pair dispatch is only a diagnostic for SVIn2')
    if args.svin2_native_timing_build is not None and args.svin2_full_qr_build is None:
        cli.error('native timing requires its verified full QR parent')
    if args.stereo_poll_build is not None and args.paced_simulator_build is not None:
        cli.error('choose one simulator probe')
    if args.render_tick_hz is not None and args.stereo_poll_build is None:
        cli.error('render tick cadence requires the isolated bridge probe')
    core_required = args.render_profile in ('stereo-first','spectrum-on-draw','spectrum-optical-only')
    if core_required and args.render_core_probe is None:
        cli.error('the requested render profile needs a matching core probe')
    if args.svin2_full_qr_build is not None and args.feedback_source != 'svin2':
        cli.error('the QR candidate is only available for the SVIn2 feedback arm')
    sys.path.insert(0, str(PHASE2))
    import run_comparison

    source = args.feedback_source
    profile = SVIN2_PROFILE if source == 'svin2' else ()
    lane = 'hold_physics' if args.physics_only else 'hold_smoke'
    out = ROOT / 'evidence/phase4' / f'{args.case}_{source}_{lane}_{args.sequence:02d}'
    try:
        native = (verified_full_qr(args.svin2_full_qr_build, run_comparison.NATIVE)
                  if args.svin2_full_qr_build is not None else None)
    except (OSError, ValueError, KeyError, TypeError) as error:
        cli.error(str(error))
    paced_sim = None
    render_runtime_marker = None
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
    render_env = {key: '0' for values in RENDER_PROFILES.values() for key in values
                  if key.startswith('STAGE4_')}
    render_env.update(RENDER_PROFILES[args.render_profile])
    probes = {}
    try:
        if args.svin2_native_timing_build is not None:
            proof = json.loads(args.svin2_native_timing_build.read_text())
            traced_native = Path(proof['candidate']).resolve()
            if (proof.get('passed') is not True
                    or proof.get('only_replaced_archive_members') != ['Map.cpp.o','ThreadedKFVio.cpp.o']
                    or proof.get('environment', {}).get('STAGE2_B0_PIPE_LATENCY_TRACE') != '1'
                    or sha256(native.read_bytes()).hexdigest() != proof['full_qr_parent_sha256']
                    or sha256(traced_native.read_bytes()).hexdigest() != proof['candidate_sha256']):
                raise ValueError('native timing build is not provenanced against the full QR parent')
            native = traced_native
            probes['native_timing'] = args.svin2_native_timing_build
        if args.render_core_probe is not None:
            proof = json.loads(args.render_core_probe.read_text())
            core = Path(proof['library']).resolve()
            render_runtime_marker = proof.get('runtime_marker')
            if render_runtime_marker is not None and (
                    not isinstance(render_runtime_marker, str) or not render_runtime_marker.strip()):
                raise ValueError('invalid configured render-core runtime marker')
            frozen_core = run_comparison.CLOCK/'core-install/lib/libStonefish.so'
            if (sha256(core.read_bytes()).hexdigest() != proof['library_sha256']
                    or sha256(frozen_core.read_bytes()).hexdigest() != proof['baseline_sha256']):
                raise ValueError('render core probe provenance does not match the frozen core')
            render_env['STAGE4_STEREO_TIMELINE'] = '0' if args.omit_stereo_gpu_trace else '1'
            # Probe library has identical ABI. Only this subprocess loads it.
            bridge = run_comparison.CLOCK/'bridge-install/lib'
            render_env['LD_LIBRARY_PATH'] = f'{core.parent}:{bridge}:{os.environ.get("LD_LIBRARY_PATH","")}'
            probes['render_core'] = args.render_core_probe
        if args.stereo_poll_build is not None:
            proof = json.loads(args.stereo_poll_build.read_text())
            paced_sim = Path(proof['binary']).resolve()
            frozen_sim = run_comparison.CLOCK/'bridge-install/lib/stonefish_ros2/stonefish_simulator'
            if (sha256(paced_sim.read_bytes()).hexdigest() != proof['binary_sha256']
                    or sha256(frozen_sim.read_bytes()).hexdigest() != proof['baseline_sha256']):
                raise ValueError('stereo poll bridge provenance does not match the frozen simulator')
            if args.stereo_poll_hz:
                render_env['STAGE4_STEREO_POLL_HZ'] = str(args.stereo_poll_hz)
            if args.render_tick_hz is not None:
                render_env['STAGE4_RENDER_TICK_HZ'] = str(args.render_tick_hz)
            probes['stereo_poll'] = args.stereo_poll_build
    except (OSError, KeyError, ValueError, TypeError) as error:
        cli.error(str(error))
    if args.thrust_clock_build is not None:
        try:
            library = verified_thrust_clock(args.thrust_clock_build)
        except (OSError, KeyError, ValueError, TypeError) as error:
            cli.error(str(error))
        bridge = run_comparison.CLOCK/'bridge-install/lib'
        render_env['LD_LIBRARY_PATH'] = f'{library.parent}:{bridge}:{os.environ.get("LD_LIBRARY_PATH","")}'
        probes['thrust_clock'] = args.thrust_clock_build
    render_config = dict(profile=args.render_profile,
                         msis_stereo_coschedule=args.render_profile!='separate-stereo-sonar',
                         stereo_first=args.render_profile=='stereo-first',
                         spectrum_on_draw=args.render_profile=='spectrum-on-draw',
                         stereo_poll_hz=args.stereo_poll_hz if args.stereo_poll_build else None,
                         render_tick_hz=args.render_tick_hz,
                         event_pair_dispatch=args.dispatch_on_pair,
                         proportional_brake=args.proportional_brake,
                         limit_brake_integral=args.limit_brake_integral,
                         camera_height=args.camera_height,
                         raw_stereo_width_height=STEREO_RASTERS[args.camera_height],
                         estimator_image_height=args.estimator_image_height or args.camera_height,
                         estimator_width_height=STEREO_RASTERS[args.estimator_image_height or args.camera_height],
                         trace_visual_support=args.trace_visual_support,
                         render_core_probe=bool(args.render_core_probe),
                         render_runtime_marker=render_runtime_marker,
                         stereo_gpu_trace=bool(args.render_core_probe and not args.omit_stereo_gpu_trace),
                         wall_pace=args.wall_pace, wall_timeout_s=args.wall_timeout_s)
    if args.physics_only:
        render_config.update(physics_only=True, profile='none_physics_only', msis_stereo_coschedule=False,
                             camera_height=None, raw_stereo_width_height=None,
                             estimator_image_height=None, estimator_width_height=None,
                             thrust_clock_probe=bool(args.thrust_clock_build))
    os.environ['STAGE4_B0_HOLD_SMOKE'] = '1'
    os.environ.pop('STAGE4_SIM_WALL_PACE', None)
    if args.paced_simulator_build is not None:
        os.environ['STAGE4_SIM_WALL_PACE'] = f'{args.wall_pace:.3f}'
    with placement(run_comparison, args.native_cpus, args.aux_cpus, paced_sim, render_env,
                   args.dispatch_on_pair, args.svin2_native_timing_build is not None,
                   args.proportional_brake,args.limit_brake_integral,args.trace_visual_support):
        capture_exit = run_comparison.main(
            [args.case, source, str(args.sequence), '--domain', str(args.domain), *profile],
            output_dir=out,
            pilot_script=HERE / 'hold_smoke_pilot.py',
            extra_topics=(JOY_TOPIC, *(CONTACT_PREFIX + name for name in CONTACTS)),
            snapshot_extra=lambda config: snapshot_extra(
                config, source, args.svin2_full_qr_build, args.wall_pace, args.paced_simulator_build,
                render_config, probes, case=args.case),
            full_qr_native=native,
            wall_timeout_s=args.wall_timeout_s or (65/args.wall_pace if args.paced_simulator_build else None),
            headless_truth=args.physics_only,
        )
    if capture_exit:
        return capture_exit
    try:
        log = (out/'run.log').read_text()
        if args.trace_visual_support and '[STAGE2_VIO_STATE]' not in log:
            raise ValueError('requested native visual-support trace missing')
        if args.thrust_clock_build and THRUST_MARKER not in log:
            raise ValueError('requested native thruster source clock marker missing')
        if render_runtime_marker and render_runtime_marker not in log:
            raise ValueError('requested render-core runtime marker missing')
        if args.stereo_poll_build and args.stereo_poll_hz and f'STAGE4_STEREO_POLL_HZ={args.stereo_poll_hz}' not in log:
            raise ValueError('requested stereo poll rate proof missing')
        if args.render_tick_hz is not None and f'STAGE4_RENDER_TICK_HZ={args.render_tick_hz}' not in log:
            raise ValueError('requested render tick rate proof missing')
        if core_required and any(
                f'{k}={v}' not in log for k,v in RENDER_PROFILES[args.render_profile].items()):
            raise ValueError('requested render behaviour marker missing')
        if render_config['stereo_gpu_trace'] and 'STAGE4_STEREO_GPU' not in log:
            raise ValueError('requested stereo timeline is missing')
        if args.paced_simulator_build is not None and f'STAGE4_SIM_WALL_PACE={args.wall_pace:.3f}' not in log:
            raise ValueError('requested wall-pace runtime proof missing')
        result = score(out, feedback_source=source)
        result['case'] = args.case
        result['requested_sim_seconds_per_wall_second'] = args.wall_pace
    except (OSError, ValueError) as error:
        result = dict(case=args.case, feedback_source=source, passed=False, error=str(error))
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
