"""Run a free-body station hold smoke in an isolated local ROS domain."""

import argparse
import ast
from contextlib import contextmanager
from hashlib import sha256
import json
from math import atan2, degrees, dist, hypot
import os
from pathlib import Path
import re
from shutil import copy2
import sys
from xml.etree import ElementTree as ET

import yaml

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
ESTIMATOR_RESIZE = {(480,360):(480,360), (720,360):(640,360)}
CURRENT_REQUEST_TOPIC = '/stage1/current/velocity'
CURRENT_AFTER_HOLD = (0., .30, 0.)
PREDICTION_SHADOW_TOPIC = '/stage2_vio/imu_prediction_shadow'
RAW_STEREO_TOPICS = ('/bluerov2/stereo/left/image_color','/bluerov2/stereo/right/image_color')


def scale_intrinsics(text, height, *, estimator_resize=False, raw_height=480):
    """Resize the virtual cameras or let the native subscriber resize each image."""
    if estimator_resize:
        if (raw_height,height) not in ESTIMATOR_RESIZE:
            raise ValueError('expected a supported same-aspect internal diagnostic resize')
        source, raster = STEREO_RASTERS[raw_height], ESTIMATOR_RESIZE[raw_height,height]
    else:
        source, raster = BASE_STEREO, STEREO_RASTERS[height]
    width_scale = raster[0] / source[0]
    height_scale = raster[1] / source[1]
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
            if len(values) != 2 or (name == 'image_dimension' and tuple(values) != source):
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


def limit_physics_workers(world, workers):
    """Use Stonefish ScenarioParser::ParseSolver's native worker setting."""
    model = ET.parse(world)
    root = model.getroot()
    solvers = root.findall('solver')
    if root.tag != 'scenario' or len(solvers) > 1:
        raise ValueError('ambiguous Stonefish solver section')
    solver = solvers[0] if solvers else ET.SubElement(root, 'solver')
    threading = solver.findall('multithreading')
    if len(threading) > 1:
        raise ValueError('ambiguous physics worker setting')
    item = threading[0] if threading else ET.SubElement(solver, 'multithreading')
    item.set('max_physics_threads', str(workers))
    model.write(world, encoding='utf-8', xml_declaration=True)


def prepare_current_step(config, target=CURRENT_AFTER_HOLD):
    """Freeze the no-current approach and the existing B1 surveyed scene."""
    world = config/'world.scn'
    model = ET.parse(world)
    currents = model.getroot().findall('.//current')
    if len(currents) != 1 or currents[0].get('type') != 'uniform':
        raise ValueError('the disturbance trial requires exactly one uniform B1 current')
    current = currents[0]
    velocity = current.find('velocity')
    subscriber = current.find('ros_subscriber')
    original = tuple(map(float, velocity.get('xyz', '').split())) if velocity is not None else ()
    condition = config/'condition.yaml'
    data = yaml.safe_load(condition.read_text())
    configured = tuple(data.get('current', {}).get('ned_mps', ()))
    if (velocity is None or len(original) != 3 or not any(abs(v) > 1e-9 for v in original)
            or configured != original
            or subscriber is None or subscriber.get('velocity') != CURRENT_REQUEST_TOPIC):
        raise ValueError('expected the existing surveyed B1 current and ROS input')
    if data.get('case') != 'B1':
        raise ValueError('expected the nominal B1 condition before disturbance setup')
    velocity.set('xyz', '0.0 0.0 0.0')
    model.write(world, encoding='utf-8', xml_declaration=True)
    data['current']['ned_mps'] = [0., 0., 0.]
    data['current_after_hold'] = dict(target_ned_mps=list(target),
                                      trigger='first_eligible_hold_tick', formal_h3=False)
    condition.write_text(yaml.safe_dump(data, sort_keys=False))
    return data['current_after_hold']


def write_disturbance_score(run, target=CURRENT_AFTER_HOLD):
    """Keep response metrics even when the ordinary hold acceptance fails."""
    trace = run/'pilot.jsonl'
    if not trace.is_file():
        return
    rows = [json.loads(line) for line in trace.read_text().splitlines()]
    request = next((r for r in rows if r['event']=='disturbance_requested'), None)
    applied = next((r for r in rows if r['event']=='disturbance_observed' and request
                    and request['mode']=='hold' and r['request_source_ns']==request['source_ns']
                    and r['source_ns']>=request['source_ns'] and r['lock_stamp_ns']==request['lock_stamp_ns']
                    and tuple(r['velocity_ned_mps'])==tuple(request['velocity_ned_mps'])==tuple(target)), None)
    after = [r for r in rows if applied and r['event']=='hold_sample'
             and r['source_ns']>=applied['source_ns'] and r['lock_stamp_ns']==applied['lock_stamp_ns']]
    phases = []
    for sample in after:
        if not phases or sample['mode'] != phases[-1]:
            phases.append(sample['mode'])
    errors = [dist(r['ne_m'], r['lock_ne_m']) for r in after]
    failed = next((r for r in rows if r['event']=='run_failed'), None)
    result = dict(scope='scripted truth-control disturbance step after latch, not H3 or SVIn2',
                  current_target_ned_mps=list(target), request=request, applied=applied,
                  bridge_applied_confirmed=applied is not None,
                  post_application_source_s=(after[-1]['source_ns']-applied['source_ns'])/1e9 if after else 0.,
                  post_application_samples=len(after), post_application_modes=phases,
                  peak_horizontal_error_m=max(errors) if errors else None,
                  last_horizontal_error_m=errors[-1] if errors else None,
                  failure_reason=failed.get('reason') if failed else None)
    with (run/'disturbance_score.json').open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')


def pre_release_flow_metrics(rows, *, feedback_source='truth'):
    samples = [r for r in rows if r['event']=='hold_sample']
    release = next((r for r in samples if r['reason']=='locked_on_release'),None)
    prior = next((r for r in reversed(samples) if release and r['mode']=='manual'
                  and r['source_ns']<release['source_ns']),None)
    requested = {r['step']:r for r in rows if r['event']=='variable_current_requested'}
    applied = [r for r in rows if r['event']=='variable_current_applied' and r['step'] in requested
               and r['request_source_ns']==requested[r['step']]['source_ns']<=r['source_ns']
               and r['velocity_ned_mps']==requested[r['step']]['velocity_ned_mps']]
    before = [r for r in applied if release and r['source_ns']<release['lock_stamp_ns']]
    before_speed = [hypot(*r['velocity_ned_mps'][:2]) for r in before]
    before_bearing = [degrees(atan2(r['velocity_ned_mps'][1],r['velocity_ned_mps'][0])) % 360 for r in before]
    failed = next((r for r in rows if r['event']=='run_failed'),None)
    braking = [r for r in samples if r['mode']=='brake']
    duration = ((braking[-1]['source_ns']-braking[0]['source_ns'])/1e9 if braking else None)
    applied_speed = [hypot(*r['velocity_ned_mps'][:2]) for r in applied]
    applied_bearing = [degrees(atan2(r['velocity_ned_mps'][1],r['velocity_ned_mps'][0])) % 360
                       for r in applied]
    scope = ('scripted already-flowing truth control comparison, not formal H3/SVIn2'
             if feedback_source=='truth' else 'rendered T5, scripted Joy, SVIn2 feedback only, not formal H3')
    return dict(scope=scope, feedback_source=feedback_source,
                  applied_speed_minmax_mps=[min(applied_speed),max(applied_speed)] if applied_speed else None,
                  applied_bearing_minmax_deg=[min(applied_bearing),max(applied_bearing)] if applied_bearing else None,
                  terminal_failure=failed.get('reason') if failed else None,
                  release_speed_mps=hypot(*release['velocity_ne_mps']) if release else None,
                  manual_sway_force_n=prior['wrench_frd'][1] if prior else None,
                  release_sway_force_n=release['wrench_frd'][1] if release else None,
                  brake_sample_span_s=duration,
                  last_filtered_brake_speed_mps=braking[-1]['filtered_speed_mps'] if braking else None,
                  applied_updates_before_joy_release=len(before),
                  applied_pre_release_speed_minmax_mps=[min(before_speed),max(before_speed)] if before_speed else None,
                  applied_pre_release_bearing_minmax_deg=[min(before_bearing),max(before_bearing)] if before_bearing else None,
                  requested_updates=len(requested),applied_matched_updates=len(applied))


def write_pre_release_flow_score(run, *, feedback_source='truth'):
    """Retain applied current and release-transition evidence, including failures."""
    trace = run/'pilot.jsonl'
    if not trace.is_file():
        return
    result = pre_release_flow_metrics([json.loads(line) for line in trace.read_text().splitlines()],
                                      feedback_source=feedback_source)
    with (run/'pre_release_flow_score.json').open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
        stream.write('\n')
    return result


def snapshot_extra(config, source, build_manifest, pace, pace_build, render_config, probes, *, case='B0',
                   current_target=CURRENT_AFTER_HOLD, hold_seconds=None, controller_overrides=None):
    headless = render_config.get('physics_only', False)
    current_step = render_config.get('current_after_hold', False)
    rendered_t5 = render_config.get('rendered_t5') is True
    (config / 'station_hold_scope.txt').write_text(
        f'{case} free-body, scripted Joy, feedback={source}, not formal BR/H.\n'
        + (f'Wall-pace diagnostic: {pace:.3f}; not realtime.\n' if pace_build else 'Nominal wall pace.\n')
        + ('Physics-only truth lane; camera and MSIS disabled.\n' if headless else '')
        + ('Zero-current approach; east current first requested in HOLD, not formal H3.\n' if current_step else '')
        + ('Verified fixture prefix only; native constraints must end before support release.\n'
           if render_config.get('bench_pinned_prefix') else '')
        + ('Truth recorded for offline evaluation only.\n' if source == 'svin2' else ''),
        encoding='utf-8',
    )
    (config/'render_lane.json').write_text(json.dumps(render_config, indent=2)+'\n')
    if render_config.get('physics_workers') is not None:
        limit_physics_workers(config/'world.scn', render_config['physics_workers'])
    if headless or rendered_t5:
        physics = {
            'case': case, 'fixture_east_limit_m': 1.0 if case in ('B1','T5') else .32,
            'fixture_spawn_world_ne_m': [-5.15, 0.],
            'joy_source': 'scripted', 'nominal_surge_mps': .30, 'formal_br_h': False,
        }
        if current_step:
            physics['current_after_hold'] = prepare_current_step(config, target=current_target)
        if hold_seconds is not None:
            physics['hold_seconds'] = float(hold_seconds)
            physics['run_limit_seconds'] = float(hold_seconds) + 14.
        if render_config.get('carry_crossflow_integral'):
            physics['carry_crossflow_integral'] = True
        if render_config.get('carry_crossflow_return'):
            physics['carry_crossflow_return'] = True
        if case == 'T5':
            condition = yaml.safe_load((config/'condition.yaml').read_text())
            current = condition['current']
            if current.get('profile')!='varying_horizontal' or current.get('variation')!='both':
                raise ValueError('T5 requires the canonical joint speed/bearing profile')
            if rendered_t5:
                original = yaml.safe_load((ROOT/'stage1/config/T5.yaml').read_text())
                if (headless or source!='svin2' or condition.get('case')!='T5'
                        or condition.get('jerlov')!=original['jerlov'] or current!=original['current']):
                    raise ValueError('rendered T5 must retain the canonical optical and joint-current profile')
                physics['rendered_t5'] = True
                copy2(ROOT/'stage1/config/T5.yaml',config/'stage1_T5.yaml')
            physics['variable_current'] = current
            copy2(ROOT/'stage1/tools/current_profile.py',config/'stage1_current_profile.py')
        (config/'hold_physics.json').write_text(json.dumps(physics, indent=2)+'\n')
    if controller_overrides:
        controller = config/'hybrid_controller.yaml'
        data = yaml.safe_load(controller.read_text())
        inner = data['/**']['ros__parameters']['cascade']['inner_loop']
        if 'yaw_kp' in controller_overrides:
            inner['Kp'][3] = float(controller_overrides['yaw_kp'])
        if 'translation_kp_scale' in controller_overrides:
            scale = float(controller_overrides['translation_kp_scale'])
            if not .05 <= scale <= 5.:
                raise ValueError('translation gain scale out of range')
            inner['Kp'][:3] = [float(v)*scale for v in inner['Kp'][:3]]
        controller.write_text(yaml.safe_dump(data, sort_keys=False))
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
                               render_config['estimator_image_height'],estimator_resize=True,
                               raw_height=render_config['camera_height']))
    if (render_config['camera_height'] == render_config['estimator_image_height'] == 720 and not re.search(
            r'^resizeFactor: 1\.0$',(config/'svin2-application.yaml').read_text(),flags=re.MULTILINE)):
        raise ValueError('native 720p control requires resizeFactor=1.0')
    if render_config.get('demo_estimator_budget'):
        from demo_svin2_profile import apply_svin2_demo_budget
        apply_svin2_demo_budget(config, iteration_limit=render_config.get('demo_optimizer_iterations') or 4,
                                keyframe_limit=render_config.get('demo_keyframe_limit') or 3,
                                keypoint_limit=render_config.get('demo_keypoint_limit') or 160,
                                half_estimator=(render_config['estimator_image_height'],
                                                render_config['camera_height'])==(360,720))
    if build_manifest is not None:
        copy2(build_manifest, config / 'svin2_build_provenance.json')
    if pace_build is not None:
        copy2(pace_build, config / 'simulator_pace_provenance.json')
    sources = ('hold_smoke_pilot.py', 'hold_smoke_topics.py', 'station_hold.py',
               'run_b0_hold_smoke.py', 'score_hold_smoke.py')
    if source == 'svin2':
        sources += ('audit_hold_smoke_truth.py',)
    if render_config.get('demo_estimator_budget'):
        sources += ('demo_svin2_profile.py',)
    if pace_build is not None:
        sources += ('build_hold_paced_sim.py',)
    if 'thrust_clock' in probes:
        sources += ('build_hold_thrust_clock.py',)
    for name in sources:
        origin = HERE / name
        if not origin.is_file():
            origin = HERE.parent / 'experiments' / 'audits' / name
        copy2(origin, config / name)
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


def verified_prediction_shadow(manifest, parent):
    info=json.loads(manifest.read_text())
    candidate=Path(info['candidate']).resolve()
    if (info.get('passed') is not True or
            info.get('only_replaced_node_object')!='CMakeFiles/okvis_node.dir/src/okvis_node.cpp.o' or
            info.get('environment',{}).get('STAGE2_IMU_PREDICTION_SHADOW')!='1' or
            sha256(parent.read_bytes()).hexdigest()!=info.get('parent_sha256') or
            sha256(candidate.read_bytes()).hexdigest()!=info.get('candidate_sha256')):
        raise ValueError('shadow build does not verify against the full-QR parent and ROS node probe')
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
              trace_visual_support=False, demo_pair_neutral=False, projection_prefilter=False,
              demo_pose_gap_neutral=False, prediction_shadow=False):
    original = runner.spawn
    original_topics = runner.TOPICS if prediction_shadow else None

    def spawn(log, jobs, label, argv, extra_env=None):
        if label == 'stonefish':
            if simulator is not None:
                argv = [str(simulator), *argv[1:]]
            extra_env = {**(extra_env or {}), **(render_env or {})}
        if label == 'router' and dispatch:
            argv = [*argv, '--dispatch-on-pair']
        if label == 'svin2' and native_trace:
            extra_env = {**(extra_env or {}), 'STAGE2_B0_PIPE_LATENCY_TRACE':'1'}
        if label == 'svin2' and projection_prefilter:
            extra_env = {**(extra_env or {}), 'STAGE2_B0_PROJECTION_PREFILTER':'1'}
        if label == 'svin2' and trace_visual_support:
            extra_env = {**(extra_env or {}), 'STAGE2_VIO_STATE_TRACE':'1'}
        if label == 'svin2' and prediction_shadow:
            extra_env = {**(extra_env or {}), 'STAGE2_IMU_PREDICTION_SHADOW':'1'}
        if label == 'pilot':
            extra_env = {**(extra_env or {}), 'STAGE4_PROPORTIONAL_BRAKE': str(int(proportional_brake)),
                         'STAGE4_LIMIT_BRAKE_INTEGRAL': str(int(limit_brake_integral)),
                         'STAGE4_DEMO_PAIR_NEUTRAL': str(int(demo_pair_neutral)),
                         'STAGE4_DEMO_POSE_GAP_NEUTRAL': str(int(demo_pose_gap_neutral))}
        mask = native_cpus if label == 'svin2' else aux_cpus
        if mask:
            argv = ['taskset', '--cpu-list', ','.join(map(str, sorted(mask))), *argv]
        return original(log, jobs, label, argv, extra_env)

    runner.spawn = spawn
    if prediction_shadow:
        runner.TOPICS=[t for t in original_topics if t not in RAW_STEREO_TOPICS]
    try:
        yield
    finally:
        runner.spawn = original
        if prediction_shadow:
            runner.TOPICS=original_topics


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--sequence', required=True, type=int)
    cli.add_argument('--domain', required=True, type=int)
    cli.add_argument('--evidence-root', type=Path, default=ROOT/'evidence/phase4',
                     help='existing filesystem for the run record and raw bag')
    cli.add_argument('--feedback-source', choices=('truth', 'svin2'), default='truth')
    cli.add_argument('--physics-only', action='store_true',
                     help='no OpenGL or optical/sonar sensors, truth control probe only')
    cli.add_argument('--case', choices=('B0','B1','T5'), default='B0')
    cli.add_argument('--rendered-t5', action='store_true',
                     help='isolated 720p T5 hold with canonical joint current and SVIn2-only feedback')
    cli.add_argument('--bench-pinned-prefix', action='store_true',
                     help='rendered T5 diagnosis: use the verified native prior only on physical support')
    cli.add_argument('--current-after-hold', action='store_true',
                     help='B1 physics-only truth probe: apply east current after achieving hold')
    cli.add_argument('--current-mps', type=float, default=None,
                     help='with --current-after-hold: east current speed m/s (default 0.30)')
    cli.add_argument('--hold-seconds', type=float, default=None,
                     help='diagnostic hold observation duration seconds (default 10, min 10)')
    cli.add_argument('--yaw-kp', type=float, default=None,
                     help='diagnostic snapshot override for cascade inner yaw Kp [N*m/(rad/s)]')
    cli.add_argument('--translation-kp-scale', type=float, default=None,
                     help='diagnostic snapshot scale for cascade inner surge/sway/heave Kp')
    cli.add_argument('--thrust-clock-build', type=Path, help='isolated physics-only bridge stamp probe provenance')
    cli.add_argument('--svin2-full-qr-build', type=Path,
                     help='verified full-state QR build summary from Stage 3')
    cli.add_argument('--svin2-native-timing-build', type=Path,
                     help='Stage 3 instrumented derivative of the verified full QR build')
    cli.add_argument('--prediction-shadow-build',type=Path,
                     help='B0 720p 1x non-commanding IMU shadow with light recording')
    cli.add_argument('--projection-prefilter', action='store_true',
                     help='explicit B0 native 720p projection-screen A/B, requires its isolated timing build')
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
    brake.add_argument('--carry-crossflow-integral', action='store_true',
                       help='preserve zero-sway integral at release in B1/T5 truth or rendered T5 SVIn2')
    cli.add_argument('--carry-crossflow-return', action='store_true',
                     help='T5-only comparison carrying sway integral at the first near-zero return step')
    cli.add_argument('--camera-height', type=int, choices=STEREO_RASTERS, default=480,
                     help='raw virtual stereo mode, preserving horizontal field of view and source rates')
    cli.add_argument('--estimator-image-height', type=int, choices=(360,),
                     help='explicit B0 fallback; internally process 360 rows, preserve the raw raster and source rate')
    cli.add_argument('--demo-estimator-budget', action='store_true',
                     help='isolated estimator-budget profile for 720p raw acquisition')
    cli.add_argument('--demo-optimizer-iterations', type=int, choices=(2,),
                     help='isolate a two-iteration solver A/B within the explicit B0 demo estimator budget')
    cli.add_argument('--demo-keyframe-limit', type=int, choices=(2,),
                     help='isolate a smaller retained camera graph within the explicit clear-water B0 budget')
    cli.add_argument('--demo-keypoint-limit', type=int, choices=(120,),
                     help='isolated B0 A/B with a lower per-eye feature cap, keeping native 720p and 10 Hz')
    cli.add_argument('--physics-workers', type=int, choices=(4,),
                     help='isolate a four-worker Stonefish physics pool on the native 720p B0 lane')
    neutral = cli.add_mutually_exclusive_group()
    neutral.add_argument('--demo-pair-neutral', action='store_true',
                     help='one zero-horizontal cycle awaiting a valid notified odometry pair, B0 demo only')
    neutral.add_argument('--demo-pose-gap-neutral', action='store_true',
                     help='one zero-horizontal B0 cycle after actual pose expiry, requiring a newer state to resume')
    cli.add_argument('--trace-visual-support', action='store_true',
                     help='record native per-eye feature and initialized-landmark observations')
    cli.add_argument('--wall-pace', type=float, default=1., help='diagnostic simulated seconds per wall second')
    cli.add_argument('--paced-simulator-build', type=Path, help='required build provenance for wall pace below 1')
    cli.add_argument('--wall-timeout-s', type=int, default=None,
                     help='outer process watchdog, including graphics initialization, without changing source-time gates')
    args = cli.parse_args()
    if args.wall_timeout_s is not None and not 65 <= args.wall_timeout_s <= 300:
        cli.error('outer wall timeout must be in [65, 300] seconds')
    if args.rendered_t5 and not (args.case=='T5' and not args.physics_only
                                and args.feedback_source=='svin2' and args.camera_height==720):
        cli.error('--rendered-t5 requires --case T5, SVIn2 feedback, and native 720p rendered sensors')
    if args.bench_pinned_prefix and not args.rendered_t5:
        cli.error('--bench-pinned-prefix requires opt-in rendered T5 SVIn2')
    if args.case in ('B1','T5') and not args.physics_only and not args.rendered_t5:
        cli.error('B1 and T5 require the isolated physics-only probe or explicit --rendered-t5')
    if args.current_after_hold and not (args.case == 'B1' and args.physics_only and args.feedback_source == 'truth'):
        cli.error('current-after-hold requires the B1 physics-only truth probe')
    if args.current_mps is not None and not args.current_after_hold:
        cli.error('--current-mps requires --current-after-hold')
    if args.current_mps is not None and not .05 <= args.current_mps <= .90:
        cli.error('--current-mps must be in [0.05, 0.90]')
    if args.hold_seconds is not None and not (args.physics_only and args.feedback_source == 'truth'
                                               and 10. <= args.hold_seconds <= 120.):
        cli.error('--hold-seconds diagnostic requires physics-only truth and [10, 120] s')
    if ((args.yaw_kp is not None or args.translation_kp_scale is not None)
            and not (args.physics_only and args.feedback_source == 'truth')):
        cli.error('controller gain diagnostic overrides require physics-only truth')
    if args.yaw_kp is not None and not .05 <= args.yaw_kp <= 20.:
        cli.error('--yaw-kp must be in [0.05, 20]')
    current_target = (0., .30, 0.) if args.current_mps is None else (0., float(args.current_mps), 0.)
    controller_overrides = {}
    if args.yaw_kp is not None:
        controller_overrides['yaw_kp'] = args.yaw_kp
    if args.translation_kp_scale is not None:
        controller_overrides['translation_kp_scale'] = args.translation_kp_scale
    truth_crossflow = (args.case in ('B1','T5') and args.physics_only
                       and args.feedback_source=='truth' and not args.current_after_hold)
    if args.carry_crossflow_integral and not (truth_crossflow or args.rendered_t5):
        cli.error('crossflow integral carry is for already-flowing B1/T5 truth or opt-in rendered T5 SVIn2')
    if args.carry_crossflow_return and not (args.case=='T5' and args.carry_crossflow_integral):
        cli.error('crossflow return carry requires the T5 crossflow release probe')
    if args.thrust_clock_build is not None and not args.physics_only:
        cli.error('thrust-clock probe is isolated to the physics-only truth arm')
    if args.physics_only and (args.feedback_source != 'truth' or args.camera_height != 480
                              or args.render_profile != 'baseline' or args.render_core_probe is not None
                              or args.stereo_poll_build is not None or args.paced_simulator_build is not None):
        cli.error('physics-only requires truth feedback, without cameras, render probes or wall pacing')
    if args.trace_visual_support and args.feedback_source != 'svin2':
        cli.error('visual-support trace requires SVIn2')
    if args.demo_estimator_budget and not (args.feedback_source == 'svin2' and args.camera_height == 720
                                           and not args.physics_only):
        cli.error('demo-estimator-budget requires SVIn2 and 720p raw acquisition')
    if args.demo_optimizer_iterations is not None and not args.demo_estimator_budget:
        cli.error('demo optimizer iterations require --demo-estimator-budget')
    if args.demo_keyframe_limit is not None and not args.demo_estimator_budget:
        cli.error('demo keyframe limit requires --demo-estimator-budget')
    if args.demo_keypoint_limit is not None and not (args.demo_estimator_budget and args.trace_visual_support):
        cli.error('demo keypoint limit requires --demo-estimator-budget and --trace-visual-support')
    if args.physics_workers is not None and not args.demo_estimator_budget:
        cli.error('physics worker comparison requires --demo-estimator-budget')
    if args.demo_pair_neutral and not (args.demo_estimator_budget and args.dispatch_on_pair):
        cli.error('demo neutral pair join requires the explicit estimator budget and exact-pair dispatch')
    if args.demo_pose_gap_neutral and not (args.case=='B0' and args.demo_estimator_budget
            and args.dispatch_on_pair and args.wall_pace==1. and args.estimator_image_height is None):
        cli.error('demo pose-gap neutral requires original-rate native 720p B0 estimator and exact pairs')
    if (args.estimator_image_height is not None
            and (args.feedback_source != 'svin2' or args.case!='B0'
                 or (args.camera_height,args.estimator_image_height) not in ESTIMATOR_RESIZE)):
        cli.error('internal estimator resize is an isolated SVIn2 B0 fallback from 480p or 720p raw')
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
    if args.prediction_shadow_build and not (args.svin2_full_qr_build and args.camera_height==720
            and args.wall_pace==1. and args.estimator_image_height is None and not args.svin2_native_timing_build):
        cli.error('prediction shadow requires original-rate native 720p with the verified full-QR parent')
    if args.projection_prefilter and not (args.svin2_native_timing_build and args.demo_estimator_budget
                                         and args.estimator_image_height is None):
        cli.error('projection screen requires the pinned native 720p B0 timing build')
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
    if args.bench_pinned_prefix:
        profile += ('--bench-pinned-prefix',)
    lane = ('hold_disturbance' if args.current_after_hold else
            'hold_physics' if args.physics_only else 'hold_smoke')
    evidence_root=args.evidence_root.resolve()
    if not evidence_root.is_dir():
        cli.error('--evidence-root must be an existing directory')
    out = evidence_root / f'{args.case}_{source}_{lane}_{args.sequence:02d}'
    try:
        native = (verified_full_qr(args.svin2_full_qr_build, run_comparison.NATIVE)
                  if args.svin2_full_qr_build is not None else None)
        if args.prediction_shadow_build:
            native=verified_prediction_shadow(args.prediction_shadow_build,native)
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
    if args.prediction_shadow_build:
        probes['prediction_shadow']=args.prediction_shadow_build
    try:
        if args.svin2_native_timing_build is not None:
            proof = json.loads(args.svin2_native_timing_build.read_text())
            traced_native = Path(proof['candidate']).resolve()
            base_objects = ['Map.cpp.o','ThreadedKFVio.cpp.o']
            if proof.get('comparison') == 'STAGE2_B0_PROJECTION_PREFILTER':
                parent = ROOT/'.local/b0-full-qr-latency-probe-03/okvis_node'
                if (proof.get('timing_parent_sha256') != sha256(parent.read_bytes()).hexdigest()
                        or not args.demo_estimator_budget):
                    raise ValueError('projection screen was not derived from the known B0 timing binary')
                base_objects += ['Frontend.cpp.o','VioKeyframeWindowMatchingAlgorithm.cpp.o']
            elif args.projection_prefilter:
                raise ValueError('the selected timing build does not contain the projection screen')
            if (proof.get('passed') is not True
                    or proof.get('only_replaced_archive_members') != base_objects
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
                         estimator_width_height=(ESTIMATOR_RESIZE[args.camera_height,args.estimator_image_height]
                                                 if args.estimator_image_height else STEREO_RASTERS[args.camera_height]),
                         demo_estimator_budget=args.demo_estimator_budget,
                         demo_optimizer_iterations=args.demo_optimizer_iterations,
                         demo_keyframe_limit=args.demo_keyframe_limit,
                         demo_keypoint_limit=args.demo_keypoint_limit,
                         projection_prefilter=args.projection_prefilter,
                         physics_workers=args.physics_workers,
                         demo_pair_neutral=args.demo_pair_neutral,
                         demo_pose_gap_neutral=args.demo_pose_gap_neutral,
                         prediction_shadow=bool(args.prediction_shadow_build),
                         omitted_recorded_raw_topics=RAW_STEREO_TOPICS if args.prediction_shadow_build else (),
                         trace_visual_support=args.trace_visual_support,
                         bench_pinned_prefix=args.bench_pinned_prefix,
                         render_core_probe=bool(args.render_core_probe),
                         render_runtime_marker=render_runtime_marker,
                         current_after_hold=args.current_after_hold,
                         current_target_ned_mps=list(current_target) if args.current_after_hold else None,
                         hold_seconds=args.hold_seconds,
                         controller_overrides=controller_overrides or None,
                         rendered_t5=args.rendered_t5,
                         carry_crossflow_integral=args.carry_crossflow_integral,
                         carry_crossflow_return=args.carry_crossflow_return,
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
                   args.proportional_brake,args.limit_brake_integral,args.trace_visual_support,args.demo_pair_neutral,
                   args.projection_prefilter,demo_pose_gap_neutral=args.demo_pose_gap_neutral,
                   prediction_shadow=bool(args.prediction_shadow_build)):
        capture_exit = run_comparison.main(
            [args.case, source, str(args.sequence), '--domain', str(args.domain), *profile],
            output_dir=out,
            pilot_script=HERE / 'hold_smoke_pilot.py',
            extra_topics=(JOY_TOPIC, *(CONTACT_PREFIX + name for name in CONTACTS),
                          *((PREDICTION_SHADOW_TOPIC,) if args.prediction_shadow_build else ()),
                          *((CURRENT_REQUEST_TOPIC,) if args.current_after_hold or args.case=='T5' else ())),
            snapshot_extra=lambda config: snapshot_extra(
                config, source, args.svin2_full_qr_build, args.wall_pace, args.paced_simulator_build,
                render_config, probes, case=args.case, current_target=current_target,
                hold_seconds=args.hold_seconds, controller_overrides=controller_overrides),
            full_qr_native=native,
            wall_timeout_s=args.wall_timeout_s or (65/args.wall_pace if args.paced_simulator_build else None),
            headless_truth=args.physics_only, allow_rendered_t5=args.rendered_t5,
        )
    flow_result = None
    if args.current_after_hold:
        write_disturbance_score(out if out.exists() else out.with_name(out.name + '_failed'),
                                target=current_target)
    elif args.case in ('B1','T5'):
        flow_result = write_pre_release_flow_score(out if out.exists() else out.with_name(out.name + '_failed'),
                                                   feedback_source=source)
    if capture_exit:
        return capture_exit
    try:
        log = (out/'run.log').read_text()
        if args.trace_visual_support and '[STAGE2_VIO_STATE]' not in log:
            raise ValueError('requested native visual-support trace missing')
        if args.projection_prefilter and '[STAGE2_B0_PROJECTION_PREFILTER] enabled=1' not in log:
            raise ValueError('requested projection screen marker missing')
        if args.thrust_clock_build and THRUST_MARKER not in log:
            raise ValueError('requested native thruster source clock marker missing')
        if render_runtime_marker and render_runtime_marker not in log:
            raise ValueError('requested render-core runtime marker missing')
        if args.stereo_poll_build and args.stereo_poll_hz and f'STAGE4_STEREO_POLL_HZ={args.stereo_poll_hz}' not in log:
            raise ValueError('requested stereo poll rate proof missing')
        if args.render_tick_hz is not None and f'STAGE4_RENDER_TICK_HZ={args.render_tick_hz}' not in log:
            raise ValueError('requested render tick rate proof missing')
        if (args.physics_workers is not None
                and f'Multithreading physics using {args.physics_workers} threads.' not in log):
            raise ValueError('requested Stonefish physics worker count not applied')
        if core_required and any(
                f'{k}={v}' not in log for k,v in RENDER_PROFILES[args.render_profile].items()):
            raise ValueError('requested render behaviour marker missing')
        if render_config['stereo_gpu_trace'] and 'STAGE4_STEREO_GPU' not in log:
            raise ValueError('requested stereo timeline is missing')
        if args.paced_simulator_build is not None and f'STAGE4_SIM_WALL_PACE={args.wall_pace:.3f}' not in log:
            raise ValueError('requested wall-pace runtime proof missing')
        if args.case=='T5' and (flow_result is None or any(
                v is None or v[0]>=v[1] for v in (
                    flow_result['applied_pre_release_speed_minmax_mps'],
                    flow_result['applied_pre_release_bearing_minmax_deg']))):
            raise ValueError('no proof that T5 speed and bearing both varied before Joy release')
        result = score(out, feedback_source=source)
        result['case'] = args.case
        result['requested_sim_seconds_per_wall_second'] = args.wall_pace
        if args.demo_pose_gap_neutral:
            result['demo_pose_gap_neutral_enabled'] = True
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
