"""Run the B0 survey or an opt-in known-scene B1/T5 current comparison."""

import argparse
from hashlib import sha256
import json
from math import ceil
import os
from pathlib import Path
import re
import shutil
import sys
from types import ModuleType
from wait_camera import wrap as wait_camera_wrap
from xml.etree import ElementTree as ET

from contour_survey_reference import CONTACTS, PHASE2, ROOT
from contour_multiview_reference import TASK_SECONDS
from pipe_functional_bay import BAY_CONTACT, BAY_ENTRY_COVERAGE_SECONDS, BAY_OBSERVED_START_SECONDS, BAY_SECONDS, install_bay
from run_b0_contour_survey import PROFILE, SOURCE
from rear_pillar_survey_reference import (
    RECOVERY_END_S as REAR_RECOVERY_END_S, TASK_SECONDS as REAR_PILLAR_SECONDS,
    SIDE_RECOVERY_END_S, SIDE_TASK_SECONDS, RING_SECONDS, RING_RECOVERY,
)
from side_pillar_survey_reference import TASK_SECONDS as SIDE_PILLAR_SECONDS
from pipe_survey_reference import (
    EARLY_SECONDS, OBLIQUE_SECONDS, REVISIT_SECONDS, TASK_SECONDS as PIPE_SECONDS,
    STATION_SECONDS, TIMING_SECONDS, install_fixture, install_floor_look_rig,
)


HERE = Path(__file__).resolve().parent
REFERENCE = HERE / 'contour_multiview_reference.py'
WALL_TIMEOUT = 96
STAGE4 = ROOT / 'stage4'
OFFSCREEN_MARKER = 'STAGE4_OFFSCREEN_LOADING_THREAD=disabled'
DEMO_PACE = .60
FLAT_MAP_MAX_AGE_MS = 1500
FLAT_TRACK_SECONDS = 60
FLAT_ROLLING_SECONDS = 120
RAW_STEREO_IMAGES = ('/bluerov2/stereo/left/image_color','/bluerov2/stereo/right/image_color')


def pillar_sensor_command(path, *, fls=False):
    from run_b0_native_timing_replay import TOPICS
    if fls:
        from fls_profile import recording
        TOPICS=recording(TOPICS)
    return ['ros2', 'bag', 'record', '--node-name', 'pillar_sensor_recorder',
            '--storage', 'sqlite3', '-o', str(path.resolve()), '--compression-mode', 'message',
            '--compression-format', 'zstd', '--compression-threads', '1',
            '--compression-queue-size', '256', *TOPICS]


def tracking_record_topics(topics, light):
    return [topic for topic in topics if not light or topic not in RAW_STEREO_IMAGES]


def comparison_profile(case, bench_pinned_prefix):
    if not bench_pinned_prefix:
        return PROFILE
    if case != 'B1':
        raise ValueError('the measured supported prefix is exposed only in B1')
    return (*PROFILE, '--bench-pinned-prefix')


def b1_pinned_prefix_provenance(scene, candidate_sha256):
    glue = ET.parse(scene).find("./glue[@name='stage2_comparison_support']")
    if (glue is None or glue.get('activated')!='true'
            or glue.find("first_body[@name='bluerov2/base_link']") is None
            or glue.find("second_body[@name='fixture_anchor/base_link']") is None
            or glue.find("ros_service[@topic='/stage2_comparison/support']") is None):
        raise ValueError('B1 measured initializer requires the physical startup fixture')
    return dict(
        native_flag='STAGE2_VIO_BENCH_PINNED=verified_fixture_prefix_3s',
        startup_mode='supported_stationary',prefix_from_first_imu_source_ns=3_000_000_000,
        release_gate='unchanged physical support service, >=6s pilot source time',
        expected_source_marker='[STAGE2_BENCH_FIXTURE]',
        acceptance='last constrained source_ns must strictly precede support_release_requested',
        build_sha256=candidate_sha256)


def bay_map_config(refresh_stationary, *, latest_observation=False, anchor_latest=False):
    from run_b0_rtab_rate_replay import config_for

    profile = 'linear-half-2hz-latest' if latest_observation else 'linear-half-2hz'
    config = config_for(profile,octomap_raytrace=True)
    if anchor_latest:
        # Anchor the local map at the current odometry pose. The native map
        # and TF identity are still checked on every planning/control cycle.
        config['/**']['ros__parameters']['RGBD/OptimizeFromGraphEnd']='true'
    if refresh_stationary:
        parameters=config['/**']['ros__parameters']
        # Use new sensor observations even without vehicle motion. Keep the
        # 2 Hz processing cap and do not re-stamp a cached map downstream.
        parameters.update({'RGBD/LinearUpdate':'0','RGBD/AngularUpdate':'0'})
    return config


def has_runtime_marker(log, marker):
    # The merged log can append a process's marker to an unfinished stderr line.
    return re.search(re.escape(marker) + r'[ \t\r]*$', log, re.M) is not None


def demo_cpu_mask(value):
    if str(STAGE4) not in sys.path:
        sys.path.append(str(STAGE4))
    from run_b0_hold_smoke import cpu_mask

    return cpu_mask(value)


def demo_command(label, argv, native_cpus, aux_cpus, dispatch_on_pair):
    if label == 'router' and dispatch_on_pair:
        argv = [*argv, '--dispatch-on-pair']
    mask = native_cpus if label == 'svin2' else aux_cpus
    if mask:
        argv = ['taskset', '--cpu-list', ','.join(map(str, sorted(mask))), *argv]
    return argv


def bay_live_query_jobs(result, *, actual_start_max_age_ms=None, observe_demo_tail=False,
                        task_seconds=BAY_SECONDS, tracking=False, replan_on_native_map=False,
                        actual_start_only=False, endpoint_clearance=False, dispatch_pose=False, preview_turn=False):
    common = [sys.executable, str(HERE/'probe_live_bay_3d.py'), '--pilot', str(result/'pilot.jsonl')]
    window = ['--task-seconds', str(task_seconds), *(['--observe-demo-tail'] if observe_demo_tail else [])]
    ros = ['--ros-args', '-p', 'use_sim_time:=true']
    jobs = {} if actual_start_only else {
        'pipe_3d_query': [*common, '--output', str(result/'live_3d_queries.jsonl'), *window, *ros]}
    if actual_start_max_age_ms is not None:
        jobs['pipe_3d_actual_start'] = [*common, '--output', str(result/'live_3d_actual_start.jsonl'), *window,
                                       '--start-from-admitted-pose', '--live-map-max-age-ms',
                                       str(actual_start_max_age_ms), *(['--tracking-guidance'] if tracking else []),
                                       *(['--preview-turn'] if preview_turn else []),
                                       *(['--dispatch-pose'] if dispatch_pose else []),
                                       *(['--endpoint-clearance'] if endpoint_clearance else []),
                                       *(['--replan-on-native-map'] if replan_on_native_map else []), *ros,
                                       '-r', '__node:=stage3_live_bay_3d_actual_start']
    return jobs


def flat_nav2_jobs(result, snapshot, task_seconds, *, rolling=False, known_fixture=False):
    from flat_nav2 import planner_jobs

    return {
        **planner_jobs(snapshot/'flat_nav2.yaml'),
        'flat_nav2_observer': [sys.executable,str(HERE/'probe_live_bay_3d.py'),
                               '--pilot',str(result/'pilot.jsonl'),
                               '--output',str(result/'live_3d_actual_start.jsonl'),
                               '--task-seconds',str(task_seconds), '--start-from-admitted-pose',
                               '--live-map-max-age-ms',str(FLAT_MAP_MAX_AGE_MS),
                               '--tracking-guidance','--flat-nav2',
                               *(['--flat-swept-clearance'] if rolling else []),
                               *(['--flat-known-fixture'] if known_fixture else []),
                               '--ros-args','-p','use_sim_time:=true'],
    }


def pillar_estimator_command(command, mode, sonar_min_run=3):
    """Leave the depth controller and recorder live in all three trials."""
    if sonar_min_run != 3:
        keys = [v for v in command if str(v).startswith('sonar_beam_min_run:=')]
        if mode != 'fusion' or sonar_min_run != 2 or keys != ['sonar_beam_min_run:=3']:
            raise ValueError('expected a single B0 three-bin sonar setting in fusion mode')
        return ['sonar_beam_min_run:=2' if v == keys[0] else v for v in command]
    if mode == 'fusion':
        return command
    if mode not in ('vio', 'vio-pressure') or any(str(v).startswith('sonar_beam_topic:=') for v in command):
        raise ValueError('unexpected pillar estimator inputs')
    cmd = [*command, '-p', 'sonar_beam_topic:=/stage2_vio/private_unused_range']
    if mode == 'vio':
        original = 'depth_pressure_topic:=/stage2/feedback/svin2_pressure'
        if cmd.count(original) != 1:
            raise ValueError('expected exactly one live pressure input')
        cmd[cmd.index(original)] = 'depth_pressure_topic:=/stage2_vio/private_unused_pressure'
    return cmd


def apply_demo_stereo(config, budget):
    """Change both simulated sensors and their matched native calibration."""
    if str(STAGE4) not in sys.path:
        sys.path.append(str(STAGE4))
    from run_b0_hold_smoke import apply_stereo_raster

    application = config / 'svin2-application.yaml'
    if len(re.findall(r'^resizeFactor: 1\.0$', application.read_text(), re.M)) != 1:
        raise ValueError('native 720p live mapping requires resizeFactor=1.0')
    condition = config / 'condition.yaml'
    updated, count = re.subn(r'^camera_profile: 480p$', 'camera_profile: 720p',
                             condition.read_text(), flags=re.M)
    if count != 1:
        raise ValueError('expected one original 480p camera profile')
    apply_stereo_raster(config, 720)
    condition.write_text(updated)
    if budget:
        from demo_svin2_profile import apply_svin2_demo_budget
        apply_svin2_demo_budget(config)
        shutil.copy2(STAGE4 / 'demo_svin2_profile.py', config / 'demo_svin2_profile.py')


def apply_pillar_full_budget(application):
    text = application.read_text()
    for key, expected in [('numKeyframes', '5'), ('maxNoKeypoints', '400'), ('maxIterations', '10')]:
        if re.findall(rf'^ *{key}: (.+)$', text, re.M) != [expected]:
            raise ValueError(f'unexpected B0 budget for {key}')
    application.write_text(text.replace('maxIterations: 10', 'maxIterations: 20'))


def apply_pillar_iteration_probe(application, *, steps=20, adaptive=False):
    """Retain convergence tests. Adaptive replay uses the native timing callback after four steps."""
    if adaptive and steps != 8:
        raise ValueError("adaptive pillar replay requires an eight-step cap")
    if steps not in (4, 6, 8, 12, 20):
        raise ValueError('unexpected pillar solver budget')
    text = application.read_text()
    expected = '  minIterations: 3\n  maxIterations: 20\n  timeLimit: 0.035\n'
    if text.count(expected) != 1 or len(re.findall(r'^ *minIterations:', text, re.M)) != 1:
        raise ValueError('unexpected pillar solver configuration')
    replacement = f'  minIterations: {4 if adaptive else steps}\n  maxIterations: {steps}\n  timeLimit: 0.035\n'
    application.write_text(text.replace(expected, replacement))


def verified_b0_trial(path, parent_manifest):
    """Return the executable and the exact bytes to archive together."""
    manifest = path.read_bytes()
    trial = json.loads(manifest)
    parent = json.loads(parent_manifest)
    binary = Path(trial['candidate']).resolve(strict=True)
    if (trial['passed'] is not True or trial['parent_sha256'] != parent['candidate_sha256']
            or sha256(binary.read_bytes()).hexdigest() != trial['candidate_sha256']):
        raise ValueError('invalid B0 trial chain')
    return binary, manifest


def apply_b0_bias_prior(application, *, gyro_only=False, accel_only=False):
    """B0 stationary fixture only. Preserve process noise and all live measurements."""
    text = application.read_text()
    # Conservative relative to the sampling error of the first 50 static IMU samples.
    if gyro_only and accel_only:
        raise ValueError('conflicting B0 IMU prior modes')
    changes = [] if accel_only else [('sigma_bg', '0.03', '0.0002')]
    if not gyro_only:
        changes.append(('sigma_ba', '0.1', '0.002'))
    for key, old, new in changes:
        original = f'  {key}: {old}\n'
        if text.count(original) != 1 or len(re.findall(rf'^ *{key}:', text, re.M)) != 1:
            raise ValueError(f'unexpected B0 IMU prior for {key}')
        text = text.replace(original, f'  {key}: {new}\n')
    application.write_text(text)


def apply_b0_imu_window(application):
    """Retain five recent frames in the B0 optimizer without changing the IMU rate."""
    data = application.read_text()
    if re.findall(r'^ *numImuFrames:.*$', data, re.M) != ['numImuFrames: 3']:
        raise ValueError('unexpected B0 IMU window')
    application.write_text(data.replace('numImuFrames: 3', 'numImuFrames: 5'))


def apply_stereo_contrast(application):
    text = application.read_text()
    if (text.count('\nisCLAHE: false\n') != 1 or text.count('\n  maxNoKeypoints: 400\n') != 1
            or re.search(r'^(histogramMethod|claheClipLimit|claheTilesGridSize):', text, re.M)):
        raise ValueError('unexpected native stereo preprocessing profile')
    text = text.replace('\nisCLAHE: false\n', '\nhistogramMethod: CLAHE\nclaheClipLimit: 2.0\n')
    application.write_text(text.replace('\n  maxNoKeypoints: 400\n', '\n  maxNoKeypoints: 160\n'))


def apply_estimator_resize(config, raw_height):
    if str(STAGE4) not in sys.path:
        sys.path.append(str(STAGE4))
    from run_b0_hold_smoke import scale_intrinsics

    application = config / 'svin2-application.yaml'
    application.write_text(scale_intrinsics(application.read_text(), 360,
                                            estimator_resize=True, raw_height=raw_height))


def verified_offscreen_core(provenance, frozen_core):
    proof = json.loads(provenance.read_text())
    core = Path(proof['library']).resolve()
    if (core.name != frozen_core.name
            or proof.get('runtime_marker') != OFFSCREEN_MARKER
            or sha256(core.read_bytes()).hexdigest() != proof['library_sha256']
            or sha256(frozen_core.read_bytes()).hexdigest() != proof['baseline_sha256']):
        raise ValueError('offscreen core provenance does not match the frozen core and runtime marker')
    return core


def verified_paced_simulator(provenance, frozen_simulator):
    proof = json.loads(provenance.read_text())
    candidate = Path(proof['binary']).resolve()
    if (candidate.name != frozen_simulator.name
            or sha256(frozen_simulator.read_bytes()).hexdigest() != proof['baseline_sha256']
            or sha256(candidate.read_bytes()).hexdigest() != proof['binary_sha256']
            or proof.get('scope') != 'SetRealtimeFactor before startup only; not a realtime performance run'):
        raise ValueError('isolated Stage 4 pacing build does not match the frozen simulator')
    return candidate


def verified_stereo_poll_bridge(provenance, frozen_simulator, *, half_rate=False):
    proof = json.loads(provenance.read_text())
    candidate = Path(proof['binary']).resolve()
    if (candidate.name != frozen_simulator.name
            or (half_rate and proof.get('pace_env') != 'STAGE4_SIM_WALL_PACE')
            or proof.get('runtime_env') != 'STAGE4_STEREO_POLL_HZ'
            or sha256(frozen_simulator.read_bytes()).hexdigest() != proof['baseline_sha256']
            or sha256(candidate.read_bytes()).hexdigest() != proof['binary_sha256']):
        raise ValueError('stereo poll bridge provenance does not match the frozen simulator')
    return candidate


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=231)
    ap.add_argument('--sequence', type=int, default=1)
    ap.add_argument('--evidence-root', type=Path, default=ROOT/'evidence/phase3',
                    help='existing directory for the run, e.g. a cloud data disk')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--side-pillars', action='store_true', help='record a separate B0 overlapping pillar survey')
    mode.add_argument('--rear-pillar', action='store_true', help='record a 720p B0 front/side/rear pillar survey')
    ap.add_argument('--pillar-corners', action='store_true',
                    help='record four simulated near-field range fans without control feedback')
    ap.add_argument('--b0-camera-hz', type=int, choices=(10,15,20,30), default=10)
    ap.add_argument('--b0-solve-stride', type=int, choices=(1,2,3), default=1)
    ap.add_argument('--b0-imu-hz', type=int, choices=(50,200), default=50)
    ap.add_argument('--b0-physics-hz', type=int, choices=(100,200), default=100)
    ap.add_argument('--control-imu-prediction',action='store_true',help='B0 local pilot only, bounded IMU prediction')
    ap.add_argument('--fls-revisit', action='store_true', help='B0 slow oscillating heading test, no translation command')
    ap.add_argument('--fls-normal-candidate', action='store_true',
                    help='log independent FLS candidate poses, never route to feedback')
    ap.add_argument('--pillar-fls-hz', type=int, choices=(2, 4, 6, 10, 20), default=6)
    ap.add_argument('--pillar-fls', action='store_true',
                    help='add original-stamp vertical FLS and the source-labelled local map')
    ap.add_argument('--pillar-rings',action='store_true',help='two B0 main pillar laps with online stereo sampling')
    ap.add_argument('--pillar-estimator',choices=('vio','vio-pressure','fusion'),default='fusion',
                    help='isolate only estimator inputs in the B0 pillar experiment')
    ap.add_argument('--rear-pillar-angled', action='store_true',
                    help='rear survey comparison: repeat horizontal path with two depths and offset looks')
    ap.add_argument('--rear-pillar-side-scan', action='store_true',
                    help='append a separate starboard-facing tangential pass after the optical survey')
    mode.add_argument('--cross-pipe', action='store_true', help='record a separate three-dimensional pipe fixture')
    mode.add_argument('--flat-avoidance', action='store_true',
                      help='fixed-depth B0 live map, SmacPlanner2D and estimated side detour')
    ap.add_argument('--flat-swept-clearance',action='store_true',
                    help='map during navigation after startup; validate only the next swept segment')
    ap.add_argument('--flat-known-fixture',action='store_true',
                    help='separate known-map B0 integration proof; live mapping remains display-only')
    ap.add_argument('--flat-known-textured-backdrop',action='store_true',
                    help='add a textured physical backdrop outside the known test basin')
    current_case = ap.add_mutually_exclusive_group()
    current_case.add_argument('--t5', action='store_true',
                              help='opt-in canonical joint T5 current for the raw 720p known-fixture regression')
    current_case.add_argument('--b1', action='store_true',
                              help='opt-in canonical clear-water B1 with constant flow and a verified applied-current startup')
    ap.add_argument('--b1-bench-pinned-prefix',action='store_true',
                    help='B1 only: reuse the verified, supported first 3s native initializer')
    ap.add_argument('--b1-tagged-backdrop',action='store_true',
                    help='B1 known-fixture optical test with a high-contrast surveyed board; no tag feedback')
    ap.add_argument('--b1-fiducial-aid',action='store_true',
                    help='B1 comparison using surveyed stereo detections as the selected estimate, with SVIn2 recorded separately')
    ap.add_argument('--b1-calibrated-trim',action='store_true',
                    help='B1 surveyed fixture only: initialize crossflow trim from the offline steady-window calibration')
    ap.add_argument('--b1-weak-current-demo',action='store_true',
                    help='separate clear-water +0.05 m/s east demonstration, not canonical B1 acceptance')
    ap.add_argument('--flat-rolling-seconds',type=int,default=FLAT_ROLLING_SECONDS,
                    help='swept test tracking budget in source seconds (8 to 135)')
    pipe_route = ap.add_mutually_exclusive_group()
    pipe_route.add_argument('--pipe-early', action='store_true', help='finish cross-pipe coverage inside the normal recovery window')
    pipe_route.add_argument('--pipe-revisit', action='store_true', help='observe upstream and return-facing downstream in one camera session')
    pipe_route.add_argument('--pipe-oblique', action='store_true', help='observe upstream and sideways back toward the lower goal')
    pipe_route.add_argument('--pipe-timing', action='store_true', help='trace the short, fixed early-dive prefix without crossing')
    pipe_route.add_argument('--pipe-stations', action='store_true', help='short forward-facing survey holds before the pipe')
    pipe_route.add_argument('--pipe-floor-look', action='store_true', help='short stations with an isolated downward stereo mount')
    pipe_route.add_argument('--pipe-functional-bay', action='store_true', help='separate B0 textured fixture with ordinary stereo sensor input')
    ap.add_argument('--pipe-bay-floor-look', action='store_true', help='aim both bay cameras down together')
    ap.add_argument('--pipe-bay-live-map', action='store_true', help='record native RTAB 3D maps during the bay survey')
    ap.add_argument('--pipe-bay-live-query', action='store_true', help='also run the read-only three-dimensional query during capture')
    ap.add_argument('--pipe-bay-live-actual-start-max-age-ms', type=int,
                    help='also run the read-only actual-start query with this positive map freshness budget')
    ap.add_argument('--pipe-bay-observed-start', action='store_true',
                    help='after the original survey, approach the mapped corridor before the read-only handoff')
    ap.add_argument('--pipe-bay-approach-brake', action='store_true',
                    help='isolate forward-speed shaping during the observed-start approach')
    ap.add_argument('--pipe-bay-entry-coverage', action='store_true',
                    help='add two displaced upstream looks at the entrance and shallow descent before handoff')
    bay_control = ap.add_mutually_exclusive_group()
    bay_control.add_argument('--pipe-bay-track', action='store_true',
                    help='experimental, paced simulation only: hand fresh native-map setpoints to the survey pilot')
    bay_control.add_argument('--pipe-bay-realtime-track', action='store_true',
                    help='original-rate isolated B0 trial with the same guarded actual-start tracker')
    ap.add_argument('--pipe-bay-track-seconds',type=int,
                    help='tracking-only source-time budget, 5 to 30 s (default 30)')
    ap.add_argument('--pillar-sonar-min-run', type=int, choices=(2, 3), default=3,
                    help='MSIS minimum consecutive bins for the B0 fusion rings experiment')
    ap.add_argument('--pillar-historical-pnp', choices=('off','on'), help='Isolated frozen B0 landmark filtering A/B')
    ap.add_argument('--pillar-480p-entry', action='store_true', help='Run only the 24 s B0 entry at native 480p')
    ap.add_argument('--pillar-sensor-bag', type=Path,
                    help='Separate losslessly compressed six-topic input bag for pillar replay')
    ap.add_argument('--pillar-record-stereo', action='store_true',
                    help='retain both raw 720p stereo streams for identical-input replay')
    orientation = ap.add_mutually_exclusive_group()
    orientation.add_argument('--pillar-retry-direct', action='store_true',
                             help='isolated B0 direct matching with four-step rejection retry, cap eight')
    orientation.add_argument('--pillar-gravity-steps', type=int, choices=(4,20),
                             help='isolated fixed-seed single-thread BRISK gravity orientation probe')
    orientation.add_argument('--pillar-image-steps', type=int, choices=(4,20),
                    help='isolated fixed-seed single-thread BRISK image orientation probe')
    ap.add_argument('--pillar-iteration-probe', action='store_true',
                    help='half-rate B0 rings only: defer time callback to the iteration cap')
    ap.add_argument('--pillar-guard-control', action='store_true',
                    help='B0 half-rate diagnostic: accept bounded XY from the guarded scan process')
    ap.add_argument('--pillar-half-rate', action='store_true', help='diagnostic 0.5x wall pace for full-budget rings')
    ap.add_argument('--pillar-full-budget', action='store_true', help='B0 rings: 400 points, 5 keyframes and 20 iterations')
    ap.add_argument('--pillar-strict-temporal', action='store_true',
                    help='Test the existing SVIn2 temporal outlier gate on B0 pillar rings')
    ap.add_argument('--pillar-gyro-prior', action='store_true',
                    help='Test tighter initial gyro bias uncertainty on B0 pillar rings only')
    ap.add_argument('--pipe-b0-bias-prior', action='store_true',
                    help='B0 simulation only: constrain initial IMU bias uncertainty after static startup')
    ap.add_argument('--pipe-msis-overlap-sector', action='store_true',
                    help='B0 diagnostic only: focus MSIS on 20.7 to 31.5 degrees, reducing map coverage')
    ap.add_argument('--pipe-stereo-contrast', action='store_true',
                    help='use local contrast enhancement and a bounded BRISK feature count in SVIn2')
    ap.add_argument('--pipe-bay-replan-on-native-map',action='store_true',
                    help='replan from the current admitted pose instead of reusing the old route on a new map')
    ap.add_argument('--pipe-track-light-recording','--pipe-bay-light-recording',action='store_true',
                    help='omit only raw stereo image payloads from the live bay bag, not from live acquisition')
    refresh = ap.add_mutually_exclusive_group()
    refresh.add_argument('--pipe-bay-refresh-stationary-map',action='store_true',
                         help='try fresh RTAB-Map observations while stopped, still at 2 Hz')
    refresh.add_argument('--pipe-bay-latest-observation',action='store_true',
                         help='assemble fresh stereo observations even when not selected as graph nodes')
    ap.add_argument('--pipe-camera-height', type=int, choices=(720,),
                    help='use native 1280x720 stereo in the live functional bay')
    ap.add_argument('--pipe-demo-estimator-budget', action='store_true',
                    help='apply the experimental workload limit without reducing native 720p resolution')
    ap.add_argument('--pipe-estimator-360p', action='store_true',
                    help='process 360p inside SVIn2 while preserving camera and mapping data')
    ap.add_argument('--pipe-offscreen-core-build', type=Path,
                    help='pin the Stage 4 offscreen-loading-only core for live mapping')
    ap.add_argument('--pipe-demo-paced-build', type=Path,
                    help='explicit 0.60x wall-paced live rehearsal, never a realtime performance run')
    ap.add_argument('--pipe-preview-turn',action='store_true',help='preview the cleared adjacent leg near a turn')
    ap.add_argument('--pipe-dispatch-pose',action='store_true',help='recheck guidance on the current pose pair')
    ap.add_argument('--pipe-velocity-xy',action='store_true',help='bounded local B0 3D horizontal velocity trial')
    ap.add_argument('--pipe-relative-depth',action='store_true',help='apply B0 guidance depth increments in pressure coordinates')
    ap.add_argument('--pipe-hold-trim',action='store_true',help='adapt depth trim only while holding at low vertical speed')
    ap.add_argument('--pipe-depth-pi', action='store_true',
                    help='B0 3D: carry bounded pressure depth integral through tracking pauses')
    ap.add_argument('--pipe-anchor-latest', action='store_true',
                    help='B0 local map trial: optimize the RTAB-Map graph from its newest node')
    ap.add_argument('--pipe-endpoint-clearance', action='store_true',
                    help='B0 only: certify the actual swept endpoint connectors on the native map')
    ap.add_argument('--pipe-optical-spectrum', action='store_true',
                    help='B0 timing probe: skip unused wave spectrum transforms on non-optical ticks')
    ap.add_argument('--pipe-stereo-first-build', type=Path,
                    help='B0 timing probe: submit the stereo pair before co-scheduled MSIS')
    ap.add_argument('--pipe-stereo-poll-build', type=Path,
                    help='use the verified 240 Hz stereo readback probe at original simulated pace')
    ap.add_argument('--pipe-native-cpus', type=demo_cpu_mask,
                    help='assign SVIn2 to comma-separated CPU IDs for native 720p live mapping')
    ap.add_argument('--pipe-aux-cpus', type=demo_cpu_mask,
                    help='assign simulation and all mapping jobs to disjoint comma-separated CPU IDs')
    ap.add_argument('--pipe-dispatch-on-pair', action='store_true',
                    help='enable the Stage 4 immediate exact-pair dispatch policy on the feedback router')
    ap.add_argument('--pipe-display-hz', type=int, choices=(5,20), help='spectator presentation only, timing diagnostic or detour prescan')
    ap.add_argument('--pipe-stereo-readback', choices=('async','sync'),
                    help='compare stereo buffer readback only, with native RGBA retained')
    ap.add_argument('--pipe-full-qr-build', type=Path, help='pin the isolated full-state QR candidate for the early survey')
    ap.add_argument('--site-survey',action='store_true',help='B0 full-site survey using the dual-pier sensor profile')
    ap.add_argument('--sonar-sweep',action='store_true',help='B0 vertical-fan multi-height pier passes and crate face')
    ap.add_argument('--detour-offset',action='store_true',help='B0 one bounded forward reposition if the side strip remains unknown')
    ap.add_argument('--detour-prescan',action='store_true',help='B0 early starboard observation during detour approach')
    ap.add_argument('--guarded-sweep',choices=('wall','orbit','full','quick','pier','detour','approach','area','crate','perimeter','pipe-return'),
                    help='B0 weak-match gate, motion guard and wall tracking, prefix or full route')
    ap.add_argument('--sweep-pace', type=float, default=.5, help='guarded B0 simulation wall pace [0.5,1)')
    ap.add_argument('--b0-five-frames', action='store_true', help='retain five recent B0 optimizer frames')
    ap.add_argument('--b0-accel-prior', action='store_true', help='B0 simulation initial accelerometer bias prior only')
    ap.add_argument('--b0-reserve',action='store_true',help='Batched native landmark matrix growth with trace')
    ap.add_argument('--b0-consensus-review',action='store_true',help='Recheck weak GP3P deletions on held-out mature landmarks')
    ap.add_argument('--b0-consensus-audit',action='store_true',help='Inspect GP3P without applying shadow results')
    ap.add_argument('--b0-tail-trace',action='store_true',help='Trace native post-solve timing in five-frame B0')
    ap.add_argument('--b0-live-orbit',action='store_true',
                    help='B0 single-pier trial: feed adaptive FLS factors to the live SVIn2 controller')
    ap.add_argument('--b0-highlight-limit',action='store_true',help='B0 pre-CLAHE local highlight limiting')
    ap.add_argument('--b0-clahe',action='store_true',help='B0 native visual contrast diagnostic')
    ap.add_argument('--b0-no-particles',action='store_true',help='B0 optical diagnostic only')
    ap.add_argument('--b0-velocity-bias', action='store_true')
    ap.add_argument('--b0-face-flow', action='store_true')
    ap.add_argument('--b0-renew-probe', action='store_true')
    ap.add_argument('--b0-launch-duration',type=int,choices=(12,24,36,48,72),default=12)
    ap.add_argument('--b0-face-track',action='store_true',help='B0 fixed-yaw static frontal range correction')
    ap.add_argument('--b0-scan-probe',action='store_true',help='B0 only: one short post-turn forward probe')
    ap.add_argument('--b0-scan-side',choices=('port','starboard'),help='isolated B0 yaw-only observation')
    ap.add_argument('--b0-stereo-2hz',action='store_true',help='2 Hz cloud generation for rolling probe')
    ap.add_argument('--b0-rolling-probe',action='store_true',help='B0 only, refresh limited probe with new stereo')
    ap.add_argument('--b0-blind-probe',action='store_true',
                    help='isolated B0 only, bounded forward exploration with partial visibility')
    ap.add_argument('--b0-known-launch',action='store_true',
                    help='simulation control comparison only: declared empty launch box')
    ap.add_argument('--local-dwb',type=Path,help='B0 local test only, native dwb_probe executable')
    ap.add_argument('--local-passage-test',action='store_true',
                    help='short B0 probability-map planning and stopping trial')
    args = ap.parse_args()
    if args.b0_solve_stride != 1 and (
            not args.guarded_sweep or args.pillar_historical_pnp or
            (args.b0_camera_hz, args.b0_solve_stride) not in ((20,2),(30,2),(30,3))):
        ap.error('split solving requires guarded stereo at 20/10, 30/15 or 30/10 Hz')
    if args.b0_camera_hz!=10 and not (args.fls_revisit and args.control_imu_prediction):
        ap.error('camera cadence trial requires B0 revisit prediction')
    fixed_navigation = (args.b0_rolling_probe and args.b0_stereo_2hz
                        and args.b0_camera_hz == 10 and args.b0_solve_stride == 1
                        and args.pillar_fls_hz == 20
                        and (args.b0_imu_hz, args.b0_physics_hz) == (200, 200))
    if args.detour_offset and not args.detour_prescan:
        ap.error('detour offset requires prescan')
    if args.detour_prescan and args.guarded_sweep!='detour':
        ap.error('prescan requires detour')
    pier_capture = args.guarded_sweep in ('pier','detour','approach')
    if args.guarded_sweep in ('approach','detour') and not args.b0_live_orbit:
        ap.error('fixed-depth approach requires the live B0 fusion profile')
    if args.b0_live_orbit and not (pier_capture and args.pillar_fls and args.pillar_corners
                                   and args.b0_solve_stride==1 and not args.pillar_historical_pnp):
        ap.error('live orbit requires the FLS pier trial with corners and full-rate solves')
    if pier_capture and not ((args.pillar_sensor_bag or args.b0_live_orbit) and args.b0_highlight_limit and
                             args.pillar_half_rate and args.pillar_fls_hz==20 and
                             (args.b0_imu_hz,args.b0_physics_hz)==(200,200) and
                             (not args.b0_accel_prior or (args.detour_prescan and args.b0_live_orbit)) and
                             not args.b0_no_particles):
        ap.error('pier capture needs the 200 Hz B0 highlight profile, 20 Hz FLS and a sensor bag')
    if not pier_capture and (args.b0_imu_hz,args.b0_physics_hz)!=(50,100) and not (
            (args.fls_revisit or fixed_navigation) and args.control_imu_prediction
            and args.b0_physics_hz % args.b0_imu_hz == 0):
        ap.error('IMU rate trial requires B0 revisit or fixed rolling navigation with prediction')
    if args.control_imu_prediction and not args.local_passage_test:
        ap.error('control prediction requires local B0 passage')
    if args.fls_revisit and (not args.fls_normal_candidate or not args.b0_scan_side or args.b0_scan_probe):
        ap.error('--fls-revisit needs the isolated 24s yaw scan and FLS candidate')
    if args.fls_normal_candidate and not args.pillar_fls:
        ap.error('--fls-normal-candidate requires --pillar-fls')
    if args.pillar_fls:
        import fls_profile
        try:
            fls_profile.check_estimator(args.pillar_estimator)
        except ValueError as exc:
            ap.error(str(exc))
        if args.pipe_msis_overlap_sector or args.pillar_sonar_min_run!=3:
            ap.error('MSIS settings are incompatible with FLS')

    if args.b0_scan_probe and (not args.b0_scan_side or args.b0_launch_duration!=36):
        ap.error('post-turn probing requires a 36 s isolated side scan')
    if args.b0_scan_side and (not args.local_passage_test or not args.b0_stereo_2hz
            or args.local_dwb or args.b0_known_launch or args.b0_launch_duration!=(36 if args.b0_scan_probe else 24)):
        ap.error('side scan requires isolated local test, 2 Hz stereo and no translation planner')
    if args.b0_stereo_2hz and not (args.b0_rolling_probe or args.b0_scan_side):
        ap.error('2 Hz test requires rolling probe')
    if args.b0_rolling_probe and not (args.b0_blind_probe and args.b0_face_track):
        ap.error('rolling probe requires blind probe and fixed-yaw face tracking')
    if args.b0_face_track and not args.local_dwb:
        ap.error('face correction requires local DWB')
    if args.b0_blind_probe and (args.b0_known_launch or not args.local_dwb):
        ap.error('blind probe requires local DWB without a declared launch box')
    if args.b0_consensus_review and (not args.b0_five_frames or args.b0_tail_trace or args.b0_consensus_audit
                                     or args.b0_solve_stride != 1):
        ap.error('consensus review requires isolated five-frame B0')
    if args.b0_consensus_audit and (not args.b0_five_frames or args.b0_tail_trace or args.b0_solve_stride != 1):
        ap.error('consensus audit requires isolated five-frame B0')
    if args.b0_reserve and not args.b0_tail_trace:
        ap.error('reserve requires B0 tail trace')
    if args.b0_tail_trace and (not args.b0_five_frames or args.b0_solve_stride != 1):
        ap.error('tail trace requires five-frame B0 with every solve')
    if args.b0_five_frames and not args.b0_accel_prior:
        ap.error('five-frame trial requires B0 accelerometer prior')
    if args.b0_accel_prior and (not args.b0_highlight_limit or args.pillar_gyro_prior or args.pipe_b0_bias_prior):
        ap.error('accelerometer trial requires isolated B0 highlight setup')
    if args.b0_highlight_limit and not (args.b0_clahe and not args.b0_no_particles
                                        and args.guarded_sweep and not args.pillar_historical_pnp):
        ap.error('native highlight trial requires B0 CLAHE with particles')
    if (args.b0_no_particles or args.b0_clahe) and not (pier_capture or (fixed_navigation and args.b0_velocity_bias)):
        ap.error('visual ablation requires fixed B0 velocity trial')
    if args.b0_velocity_bias and not args.b0_face_flow:
        ap.error('velocity correction requires face flow')
    if args.b0_face_flow and not args.b0_renew_probe:
        ap.error('face flow requires fixed rolling navigation')
    if args.b0_renew_probe and not (fixed_navigation and args.control_imu_prediction
                                    and args.b0_launch_duration in (48,72)):
        ap.error('probe renewal requires the 48s or 72s fixed navigation profile')
    if args.b0_launch_duration in (48,72) and not args.b0_renew_probe:
        ap.error('48s or 72s requires a renewable probe')
    if args.b0_launch_duration!=12 and not (args.b0_renew_probe or args.b0_known_launch or args.b0_scan_probe or
            (args.b0_stereo_2hz and args.b0_launch_duration==24)):
        ap.error('extended probe requires 24 s with 2 Hz rolling stereo or declared launch box')
    if args.local_dwb and not (args.local_passage_test and args.local_dwb.is_file()):
        ap.error('--local-dwb needs --local-passage-test and built probe')
    if args.local_passage_test and not (args.guarded_sweep=='area' and args.pillar_corners
            and args.pillar_half_rate and args.pillar_fls and args.pillar_estimator=='vio-pressure'
            and not args.b1 and not args.t5 and args.rear_pillar):
        ap.error('local passage requires isolated B0 area with FLS, vio-pressure, corners and paced simulation')
    if args.sweep_pace!=.5 and not (args.guarded_sweep and args.pillar_half_rate and .5<=args.sweep_pace<1):
        ap.error('--sweep-pace requires the pace-capable guarded sweep profile and 0.5 <= pace < 1')
    if args.guarded_sweep and (not args.sonar_sweep or not args.pillar_retry_direct
                               or args.pillar_strict_temporal or args.pillar_historical_pnp):
        ap.error('--guarded-sweep requires --sonar-sweep --pillar-retry-direct without competing visual probes')
    if args.sonar_sweep and not (args.site_survey and args.pillar_fls):
        ap.error('--sonar-sweep requires --site-survey and --pillar-fls')
    if args.site_survey and (not args.pillar_rings or args.pillar_480p_entry or args.pillar_guard_control):
        ap.error('--site-survey needs the full B0 ring sensor profile without the single-pillar guard')
    live_map = args.pipe_bay_live_map or args.flat_avoidance
    bay_tracking = args.pipe_bay_track or args.pipe_bay_realtime_track
    tracking = bay_tracking or args.flat_avoidance
    if not 1 <= args.domain <= 232 or args.domain in (73, 84, 217, 229, 230):
        ap.error('choose an unused isolated ROS domain')
    if args.sequence < 1:
        ap.error('sequence must be positive')
    pipe_diagnostic = (args.pipe_early or args.pipe_revisit or args.pipe_oblique or
                       args.pipe_timing or args.pipe_stations or args.pipe_floor_look or args.pipe_functional_bay)
    if pipe_diagnostic and not args.cross_pipe:
        ap.error('pipe route options require --cross-pipe')
    if args.pipe_bay_floor_look and not args.pipe_functional_bay:
        ap.error('--pipe-bay-floor-look requires --pipe-functional-bay')
    if args.pipe_bay_live_map and not args.pipe_functional_bay:
        ap.error('--pipe-bay-live-map requires --pipe-functional-bay')
    if args.flat_avoidance and not (args.pipe_camera_height==720 and args.pipe_demo_paced_build):
        ap.error('--flat-avoidance requires the isolated paced native 720p profile')
    if args.flat_swept_clearance and not args.flat_avoidance:
        ap.error('--flat-swept-clearance requires --flat-avoidance')
    if args.flat_known_fixture and not args.flat_swept_clearance:
        ap.error('--flat-known-fixture requires --flat-swept-clearance')
    if args.flat_known_textured_backdrop and not args.flat_known_fixture:
        ap.error('textured backdrop requires the known test basin')
    if args.t5 and (not args.flat_known_fixture or args.pipe_track_light_recording):
        ap.error('--t5 requires --flat-known-fixture and full raw stereo recording')
    if args.b1 and (not args.flat_known_fixture or args.pipe_track_light_recording):
        ap.error('--b1 requires --flat-known-fixture and full raw stereo recording')
    if args.b1_bench_pinned_prefix and not (args.b1 and args.pipe_full_qr_build):
        ap.error('--b1-bench-pinned-prefix requires --b1 and the pinned --pipe-full-qr-build')
    if args.b1_tagged_backdrop and not (args.b1 and args.flat_known_textured_backdrop):
        ap.error('--b1-tagged-backdrop requires B1 and its physical textured backdrop')
    if args.b1_fiducial_aid and (not args.b1_tagged_backdrop or args.b1_bench_pinned_prefix):
        ap.error('--b1-fiducial-aid requires the measured B1 board and no SVIn2 control initializer')
    if args.b1_calibrated_trim and not args.b1_fiducial_aid:
        ap.error('--b1-calibrated-trim requires the independently qualified B1 landmark-aided estimate')
    if args.b1_weak_current_demo and (not args.b1_fiducial_aid or args.b1_calibrated_trim):
        ap.error('weak-current demonstration requires B1 surveyed feedback without the 0.30 m/s trim prior')
    if (not 8<=args.flat_rolling_seconds<=135 or
            args.flat_rolling_seconds!=FLAT_ROLLING_SECONDS and not args.flat_swept_clearance):
        ap.error('rolling tracking budget is only valid in swept mode, from 8 to 135 seconds')
    if args.pipe_bay_live_query and not args.pipe_bay_live_map:
        ap.error('--pipe-bay-live-query requires --pipe-bay-live-map')
    if args.pipe_bay_live_actual_start_max_age_ms is not None:
        if not args.pipe_bay_live_query:
            ap.error('--pipe-bay-live-actual-start-max-age-ms requires --pipe-bay-live-query')
        if args.pipe_bay_live_actual_start_max_age_ms <= 0:
            ap.error('--pipe-bay-live-actual-start-max-age-ms must be positive')
    if args.pipe_bay_observed_start and args.pipe_bay_live_actual_start_max_age_ms is None:
        ap.error('--pipe-bay-observed-start requires the actual-start read-only probe')
    if args.pipe_bay_approach_brake and not args.pipe_bay_observed_start:
        ap.error('--pipe-bay-approach-brake requires --pipe-bay-observed-start')
    if args.pipe_bay_entry_coverage and not (args.pipe_bay_floor_look and args.pipe_bay_approach_brake):
        ap.error('--pipe-bay-entry-coverage requires --pipe-bay-floor-look and --pipe-bay-approach-brake')
    if args.rear_pillar_angled and not args.rear_pillar:
        ap.error('--rear-pillar-angled requires --rear-pillar')
    if args.rear_pillar_side_scan and (not args.rear_pillar or args.rear_pillar_angled):
        ap.error('--rear-pillar-side-scan requires the unmodified --rear-pillar optical pass')
    if args.pillar_corners:
        import pillar_corner_ranges as corners
        if not args.pillar_fls or not args.pipe_stereo_first_build:
            ap.error('--pillar-corners requires --pillar-fls and a stereo-first build')
        corner_lib = ROOT/'.local/corners42/libstonefish_ros2_interface.so'
        corner_manifest = corner_lib.parent/'manifest.json'
        if sha256(corner_lib.read_bytes()).hexdigest() != json.loads(corner_manifest.read_text())[str(corner_lib)]:
            ap.error('unexpected corner sample-clock bridge')
    if args.pillar_fls:
        from run_b0_live_opti_acoustic import FLS_LANE, install_sonar
        if not args.pillar_rings or Path(os.environ.get('STAGE1_BRIDGE_BUILD_ROOT','')).resolve()!=FLS_LANE:
            ap.error('--pillar-fls needs pillar rings and the FLS sample-clock build')
    if args.pillar_rings and (not args.rear_pillar or args.rear_pillar_side_scan or args.rear_pillar_angled
                              or args.b1 or args.t5 or args.pipe_demo_paced_build):
        ap.error('--pillar-rings requires the isolated B0 original-rate rear pillar survey')
    if args.pillar_sensor_bag is not None:
        if not args.pillar_rings or args.pillar_record_stereo or args.pipe_track_light_recording:
            ap.error('--pillar-sensor-bag requires pillar rings with the standard lightweight main bag')
        if args.pillar_sensor_bag.exists() or not args.pillar_sensor_bag.parent.is_dir():
            ap.error('--pillar-sensor-bag requires a fresh path under an existing directory')
    if args.pillar_record_stereo and (not args.pillar_rings or args.pipe_track_light_recording):
        ap.error('--pillar-record-stereo requires pillar rings without light recording')
    probe_steps = 8 if args.pillar_retry_direct else args.pillar_image_steps or args.pillar_gravity_steps
    if probe_steps:
        if not args.pipe_full_qr_build or args.pillar_iteration_probe or args.b1 or args.t5:
            ap.error('BRISK orientation probe requires an isolated B0 full QR build')
        args.pillar_iteration_probe = True
    if args.pillar_iteration_probe and (not args.pillar_half_rate or (not args.pillar_fls and args.pillar_estimator != 'fusion')
                                         or args.pillar_gyro_prior or args.pillar_guard_control
                                         or args.pillar_historical_pnp or args.pillar_strict_temporal):
        ap.error('--pillar-iteration-probe requires isolated B0 half-rate fusion rings or half-rate FLS diagnostic rings')
    if args.pillar_guard_control and (not args.pillar_half_rate or args.pillar_estimator != 'fusion'):
        ap.error('--pillar-guard-control requires half-rate B0 fusion rings')
    if args.pillar_half_rate and (not args.pillar_full_budget or not args.pipe_stereo_poll_build
                                  or args.pillar_480p_entry or not args.pillar_rings):
        ap.error('--pillar-half-rate requires full-budget rings and a pace-capable stereo poll build')
    if args.pillar_sonar_min_run != 3 and (not args.pillar_rings or args.pillar_estimator != 'fusion'):
        ap.error('--pillar-sonar-min-run 2 requires B0 pillar rings in fusion mode')
    if args.pillar_480p_entry and (not args.pillar_full_budget or args.pipe_camera_height):
        ap.error('--pillar-480p-entry requires the full B0 budget and original raster')
    if args.pillar_historical_pnp and (not args.pillar_full_budget or not args.pipe_full_qr_build):
        ap.error('--pillar-historical-pnp requires --pillar-full-budget and the verified QR base')
    if args.pillar_full_budget and (not args.pillar_rings or args.pipe_demo_estimator_budget or args.pipe_estimator_360p):
        ap.error('--pillar-full-budget requires native B0 rings without the demo budget')
    if args.pillar_strict_temporal and not args.pillar_rings:
        ap.error('--pillar-strict-temporal requires B0 pillar rings')
    if args.pillar_estimator != 'fusion' and (not args.rear_pillar or args.b1 or args.t5):
        ap.error('estimator isolation requires a B0 rear pillar experiment')
    camera_720 = args.pipe_camera_height == 720 or args.rear_pillar
    if (args.pipe_camera_height or args.pipe_demo_estimator_budget or args.pipe_offscreen_core_build) and not (live_map or args.rear_pillar):
        ap.error('720p, demo budget and offscreen options require --pipe-bay-live-map or --rear-pillar')
    if args.pipe_demo_estimator_budget and not camera_720:
        ap.error('--pipe-demo-estimator-budget requires --pipe-camera-height 720')
    if args.pipe_estimator_360p and not live_map:
        ap.error('--pipe-estimator-360p requires live mapping')
    if args.pipe_demo_paced_build and not (camera_720 and (live_map or args.rear_pillar)):
        ap.error('the paced rehearsal requires a native 720p live bay or rear-pillar survey')
    if args.pipe_preview_turn and not args.pipe_endpoint_clearance:
        ap.error('--pipe-preview-turn requires --pipe-endpoint-clearance')
    if args.pipe_dispatch_pose and not args.pipe_endpoint_clearance:
        ap.error('--pipe-dispatch-pose requires --pipe-endpoint-clearance')
    if args.pipe_velocity_xy and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-velocity-xy requires B0 original-rate bay tracking')
    if args.pipe_relative_depth and not args.pipe_hold_trim:
        ap.error('--pipe-relative-depth requires --pipe-hold-trim')
    if args.pipe_hold_trim and not args.pipe_depth_pi:
        ap.error('--pipe-hold-trim requires --pipe-depth-pi')
    if args.pipe_depth_pi and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-depth-pi requires B0 original-rate bay tracking')
    if args.pipe_anchor_latest and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-anchor-latest requires B0 original-rate bay tracking')
    if args.pipe_endpoint_clearance and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-endpoint-clearance requires B0 original-rate bay tracking')
    if args.pipe_optical_spectrum and not args.pipe_stereo_first_build:
        ap.error('--pipe-optical-spectrum requires --pipe-stereo-first-build')
    if args.pipe_stereo_first_build and (not args.pipe_stereo_poll_build or args.b1 or args.t5
                                         or args.pipe_offscreen_core_build):
        ap.error('--pipe-stereo-first-build requires the B0 stereo poll bridge without an offscreen core')
    if args.pipe_stereo_poll_build and (not (args.pipe_bay_realtime_track or args.rear_pillar) or args.pipe_demo_paced_build):
        ap.error('the stereo poll bridge requires the isolated original-rate tracking trial')
    if args.pillar_gyro_prior and (not args.pillar_rings or args.pipe_b0_bias_prior):
        ap.error('--pillar-gyro-prior requires B0 pillar rings without the bay bias prior')
    if args.pipe_b0_bias_prior and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-b0-bias-prior requires B0 original-rate bay tracking')
    if args.pipe_msis_overlap_sector and (not args.pipe_bay_realtime_track or args.b1 or args.t5):
        ap.error('--pipe-msis-overlap-sector requires B0 original-rate bay tracking')
    if args.pipe_stereo_contrast and not (args.pipe_bay_realtime_track and args.pipe_estimator_360p
                                         and not args.pipe_camera_height):
        ap.error('--pipe-stereo-contrast requires original-rate 480p bay tracking with the 360p estimator')
    if args.pipe_bay_track and (not args.pipe_bay_approach_brake or not args.pipe_demo_paced_build
                               or args.pipe_bay_live_actual_start_max_age_ms>1500):
        ap.error('tracking requires the paced guarded approach and a map age of at most 1500 ms')
    if args.pipe_bay_realtime_track and (not args.pipe_bay_approach_brake or args.pipe_demo_paced_build
                                       or args.pipe_bay_live_actual_start_max_age_ms>1500):
        ap.error('original-rate tracking requires the guarded approach, no pace override, and a map age of at most 1500 ms')
    if args.pipe_bay_track_seconds is not None and (not bay_tracking or not 5<=args.pipe_bay_track_seconds<=30):
        ap.error('--pipe-bay-track-seconds requires tracking and a duration of 5 to 30 source seconds')
    if args.pipe_bay_replan_on_native_map and not bay_tracking:
        ap.error('--pipe-bay-replan-on-native-map requires tracking')
    if args.pipe_track_light_recording and not live_map:
        ap.error('--pipe-bay-light-recording requires --pipe-bay-live-map')
    if args.pipe_bay_refresh_stationary_map and not bay_tracking:
        ap.error('--pipe-bay-refresh-stationary-map requires the tracker proof lane')
    if args.pipe_bay_latest_observation and not live_map:
        ap.error('--pipe-bay-latest-observation requires --pipe-bay-live-map')
    tracking_s=args.pipe_bay_track_seconds or 30
    split_cpus = args.pipe_native_cpus is not None or args.pipe_aux_cpus is not None
    explicit_dispatch = split_cpus or args.pipe_dispatch_on_pair
    if split_cpus and not (camera_720 and (live_map or args.rear_pillar)):
        ap.error('affinity requires a native 720p live bay or rear-pillar survey')
    if args.pipe_dispatch_on_pair and not (live_map or (camera_720 and args.rear_pillar)):
        ap.error('pair dispatch requires a live map or native rear-pillar survey')
    if split_cpus and (not args.pipe_native_cpus or not args.pipe_aux_cpus
                       or args.pipe_native_cpus & args.pipe_aux_cpus):
        ap.error('provide both non-overlapping --pipe-native-cpus and --pipe-aux-cpus masks')
    if args.pipe_full_qr_build and not (pipe_diagnostic or args.flat_avoidance or args.rear_pillar):
        ap.error('--pipe-full-qr-build is limited to experimental mapping routes')
    if args.pipe_stereo_readback is not None and not args.pipe_timing:
        ap.error('stereo readback is limited to the short timing diagnostic')
    if args.pipe_display_hz is not None and not (args.pipe_timing or args.detour_prescan):
        ap.error('display rate requires timing diagnostic or detour prescan')
    build = json.loads(args.pipe_full_qr_build.read_text()) if args.pipe_full_qr_build else None
    stem = ('flat_known_fixture' if args.flat_known_fixture else 'flat_rolling' if args.flat_swept_clearance
            else 'flat_avoidance' if args.flat_avoidance else
            'cross_pipe_survey' if args.cross_pipe else
            'rear_pillar_side_scan' if args.rear_pillar_side_scan else
            'rear_pillar_survey' if args.rear_pillar else
            'side_pillar_survey' if args.side_pillars else 'multiview_survey')
    evidence_root = args.evidence_root.resolve()
    if not evidence_root.is_dir():
        ap.error('--evidence-root must be an existing directory')
    case = 'B1' if args.b1 else 'T5' if args.t5 else 'B0'
    selected = 'fusion' if args.b1_fiducial_aid else 'svin2'
    profile = comparison_profile(case,args.b1_bench_pinned_prefix)
    if args.pillar_strict_temporal:
        profile = (*profile, '--strict-visual-temporal')
    out = evidence_root / f'{case}_{selected}_{stem}_{args.sequence:02d}'
    reference = (HERE/'pipe_survey_reference.py' if args.cross_pipe else
                 HERE/'rear_pillar_survey_reference.py' if args.rear_pillar else
                 HERE/'side_pillar_survey_reference.py' if args.side_pillars else REFERENCE)
    task_s = PIPE_SECONDS if args.cross_pipe else SIDE_PILLAR_SECONDS if args.side_pillars else TASK_SECONDS
    timeout_s = 112 if args.cross_pipe else 106 if args.side_pillars else WALL_TIMEOUT
    if args.pipe_demo_paced_build:
        timeout_s /= DEMO_PACE
    route = ('cross-pipe multiview acquisition with an independently scripted reference' if args.cross_pipe else
             'main and side pillars from overlapping right-hand views' if args.side_pillars else
             'east to north face plus shallow and deep pressure targets')
    if args.rear_pillar:
        task_s, timeout_s = REAR_PILLAR_SECONDS, 170
        route = 'B0 primary pillar forward stereo aimed inward from front via east side to rear'
        if args.rear_pillar_side_scan:
            task_s, timeout_s = SIDE_TASK_SECONDS, 275
            route += '; then starboard side-scan on a tangential return along the rear arc'
        if args.rear_pillar_angled:
            route += '; same horizontal reference with two survey depths and nonradial viewing angles'
    if args.pillar_rings:
        task_s, timeout_s = RING_SECONDS, RING_RECOVERY + 55
        if args.pillar_half_rate:
            timeout_s *= 2
        route = 'B0 two full inward-looking laps, 0.36 m descent'
        if args.site_survey:
            if args.sonar_sweep:
                from sonar_sweep_reference import SECONDS, GUARDED_END
            else:
                from site_survey_reference import SECONDS
            task_s = GUARDED_END[args.guarded_sweep] if args.guarded_sweep else SECONDS
            if args.detour_prescan:
                from sonar_sweep_reference import PRESCAN_S
                task_s+=PRESCAN_S
            timeout_s = (task_s+90)*(2 if args.pillar_half_rate else 1)
            route = 'B0 full site: main pier, crate, valve panel, side pier, pipeline and pad'
            if args.sonar_sweep:
                route = {'detour':'B0 live starboard step after bounded approach','approach':'Fixed-depth 2.12 m pier approach','pier':'Two-depth main pier capture','pipe-return':'Pad and pipe only from spawn', 'perimeter':'Both piers, high crate walls, panel and raised pipe return', 'crate':'Upper sidewalls of the crate', 'area':'Two-depth piers, crate, panel, pipeline and pad', 'quick':'Two piers, two depths each', 'wall':'B0 wall descent only', 'orbit':'B0 wall descent and first main pier orbit'}.get(
                    args.guarded_sweep, 'B0 sonar sweep: inner crate face and three depths per pier')
        if args.pillar_480p_entry:
            task_s, timeout_s = 24, 65
            route = 'B0 pillar approach only, native 480p'
    if args.local_passage_test:
        from local_passage import DURATION
        task_s,timeout_s,route=DURATION,120,'B0 local probability-map 0.5m goal and brake trial'
        if args.b0_stereo_2hz:
            task_s,timeout_s,route=args.b0_launch_duration, max(180, 2*args.b0_launch_duration+65),'B0 bounded rolling probe without launch prior'
        if args.b0_scan_side:
            route=('B0 FLS revisit ' if args.fls_revisit else 'B0 yaw-only observation ')+args.b0_scan_side
            if args.b0_scan_probe:
                route='B0 partial-visibility post-turn probe '+args.b0_scan_side
                timeout_s=240
        if args.b0_known_launch:
            task_s,timeout_s,route=args.b0_launch_duration,200,'B0 declared launch box DWB control comparison'
    if args.pipe_early:
        task_s = EARLY_SECONDS
        route = 'cross-pipe: early descent, alternating stereo views through the lower corridor'
    if args.pipe_revisit:
        task_s = REVISIT_SECONDS
        route = 'cross-pipe: upstream look and two downstream look-back views in one estimator epoch'
    if args.pipe_oblique:
        task_s = OBLIQUE_SECONDS
        route = 'cross-pipe: upstream look then two oblique lower-goal views from far side'
    if args.pipe_stations:
        task_s = STATION_SECONDS
        route = 'cross-pipe: held forward-looking stations, no scripted crossing'
    if args.pipe_floor_look:
        task_s = STATION_SECONDS
        route = 'cross-pipe: short floor-directed stereo station diagnostic'
    if args.pipe_functional_bay:
        task_s = BAY_SECONDS
        route = 'cross-pipe: isolated textured functional bay, no known-map input'
        if args.pipe_bay_floor_look:
            route += ', down-looking calibrated stereo'
    if args.pipe_bay_observed_start:
        task_s = BAY_OBSERVED_START_SECONDS
        route += ', then a scripted approach to the expected observed entrance; query stays read-only'
    if args.pipe_bay_approach_brake:
        route += ', with isolated forward-speed shaping'
    if args.pipe_bay_entry_coverage:
        task_s = BAY_ENTRY_COVERAGE_SECONDS
        timeout_s += (task_s-BAY_OBSERVED_START_SECONDS)/(DEMO_PACE if args.pipe_demo_paced_build else 1.)
        route += ', with two additional upstream stereo views of the entrance and first descent'
    if bay_tracking:
        route += f', experimental exact-map tracking after the survey, budget={tracking_s}s source time'
        # Count the survey once. The extra margin is for startup and recorder
        # discovery, not for extending the tracker source-time authority.
        pace = DEMO_PACE if args.pipe_demo_paced_build else 1.
        timeout_s=max(timeout_s,(task_s+tracking_s)/pace+60.)
    if args.flat_avoidance:
        from flat_survey_reference import FLAT_SECONDS, ROLLING_START_SETTLE_S, WEAK_DEMO_START_SETTLE_S
        reference=HERE/'flat_survey_reference.py'
        task_s=FLAT_SECONDS
        flat_tracking_s=FLAT_TRACK_SECONDS
        route='fixed-depth B0: east-side stereo survey, then native SmacPlanner2D tracking with Bar30 depth hold'
        if args.flat_swept_clearance:
            task_s,flat_tracking_s=ROLLING_START_SETTLE_S,args.flat_rolling_seconds
            if args.b1_weak_current_demo:
                task_s=WEAK_DEMO_START_SETTLE_S
            route='fixed-depth B0: stationary startup only, native live mapping while checking bounded swept steps'
        if args.flat_known_fixture:
            route=f'fixed-depth {case} known fixture: live RTAB-Map display, Nav2 on separate declared geometry, estimate={selected}'
            if args.flat_known_textured_backdrop:
                route+=', physical optical texture outside the known region'
            if args.b1_fiducial_aid:
                route+=', surveyed stereo fiducial estimate selected, SVIn2 recorded separately'
            elif args.b1_tagged_backdrop:
                route+=', contrast board changes physical appearance only; no tag feedback'
            if args.t5:
                route+=', unchanged B0 controller tested against canonical T5 joint current; not anti-current acceptance'
            if args.b1_weak_current_demo:
                route+=', separate weak-current demonstration at fixed +0.05 m/s east; not canonical B1'
            elif args.b1:
                route+=', canonical fixed +0.30 m/s east physically acknowledged before support release'
            if args.b1_calibrated_trim:
                route+=', bounded initial westward trim from prior B1 steady-command calibration'
        timeout_s=(task_s+flat_tracking_s)/DEMO_PACE+60.
    graphics_env = {}
    if args.detour_prescan and args.pipe_display_hz is not None:
        graphics_env['STAGE1_SPECTATOR_HZ'] = str(args.pipe_display_hz)
    if args.pipe_timing:
        task_s = TIMING_SECONDS
        route = 'cross-pipe: fixed short early-dive timing prefix, no crossing'
        graphics_env = dict(STAGE1_SPECTATOR_HZ=str(args.pipe_display_hz or 20),
                            STAGE1_STEREO_ASYNC_READBACK='0' if args.pipe_stereo_readback=='sync' else '1',
                            STAGE1_GRAPHICS_TIMING='1',STAGE1_STEREO_TRACE='1')
    if out.exists() or out.with_name(out.name+'_failed').exists():
        ap.error('survey path already used. Preserve its raw evidence.')
    src = SOURCE.read_text()
    edits = [
        ("    out=HERE/f'{args.case}_{args.feedback_source}_{args.sequence:02d}{suffix}'", '    out=STAGE3_OUTPUT'),
        ('            end=time.monotonic()+65', '            end=time.monotonic()+STAGE3_WALL_TIMEOUT'),
    ]
    if args.pipe_msis_overlap_sector:
        # Set before both summary creation and scene generation so they agree.
        edits.append(("args.msis_sector_bins=(0,35) if args.msis_sector=='right'",
                      "args.msis_sector_bins=(23,35) if args.msis_sector=='right'"))
    if build:
        edits += [
            ("native_build=NATIVE.parents[3]/'build'",'native_build=STAGE3_NATIVE_LIB_BUILD'),
            ("            launch('router',route)",
             "            summary['covariance_algorithm']='full_target_qr'\n            launch('router',route)"),
            ("            if args.covariance_target_qr and ",
             "            if 'STAGE2_COVARIANCE_SQRT_FULL_TARGET_QR enabled=1' not in (out/'run.log').read_text():\n"
             "                summary['completed']=False\n"
             "                raise RuntimeError('requested full-state QR marker missing')\n"
             "            if args.covariance_target_qr and "),
        ]
    if args.pipe_offscreen_core_build:
        edits.append((
            '            if args.covariance_target_qr and ',
            f'            if not STAGE3_HAS_RUNTIME_MARKER((out/\'run.log\').read_text(), {OFFSCREEN_MARKER!r}):\n'
            "                summary['completed']=False\n"
            "                raise RuntimeError('requested offscreen-loading marker missing')\n"
            '            if args.covariance_target_qr and ',
        ))
    if args.pipe_demo_paced_build or args.pillar_half_rate:
        requested_pace = args.sweep_pace if args.pillar_half_rate else DEMO_PACE
        edits.append((
            '            if args.covariance_target_qr and ',
            f"            if not STAGE3_HAS_RUNTIME_MARKER((out/'run.log').read_text(), 'STAGE4_SIM_WALL_PACE={requested_pace:.3f}'):\n"
            "                summary['completed']=False\n"
            "                raise RuntimeError('requested wall pace marker missing')\n"
            "            if args.covariance_target_qr and ",
        ))
    for old, new in edits:
        if src.count(old) != 1:
            raise RuntimeError('comparison runner output or timeout contract changed')
        src = src.replace(old, new)
    runner = ModuleType('_stage3_b0_multiview')
    runner.__file__ = str(SOURCE)
    runner.STAGE3_HAS_RUNTIME_MARKER = has_runtime_marker
    runner.__dict__.update(STAGE3_OUTPUT=out, STAGE3_WALL_TIMEOUT=timeout_s)
    exec(compile(src, str(SOURCE), 'exec'), runner.__dict__)
    if args.pillar_fls:
        runner.CLOCK = FLS_LANE
    offscreen_core = None
    paced_simulator = None
    poll_bridge = None
    if args.pipe_demo_paced_build:
        try:
            paced_simulator = verified_paced_simulator(args.pipe_demo_paced_build,
                runner.CLOCK/'bridge-install/lib/stonefish_ros2/stonefish_simulator')
        except (OSError, ValueError, KeyError, TypeError) as error:
            ap.error(f'invalid pacing build: {error}')
    if args.pipe_stereo_poll_build:
        try:
            poll_bridge = verified_stereo_poll_bridge(args.pipe_stereo_poll_build,
                runner.CLOCK/'bridge-install/lib/stonefish_ros2/stonefish_simulator', half_rate=args.pillar_half_rate)
        except (OSError, ValueError, KeyError, TypeError) as error:
            ap.error(f'invalid stereo poll build: {error}')
    stereo_core = None
    if args.pipe_stereo_first_build:
        proof = json.loads(args.pipe_stereo_first_build.read_text())
        stereo_core = Path(proof['library']).resolve()
        frozen = runner.CLOCK/'core-install/lib/libStonefish.so'
        if (stereo_core.name != frozen.name
                or sha256(stereo_core.read_bytes()).hexdigest() != proof['library_sha256']
                or sha256(frozen.read_bytes()).hexdigest() != proof['baseline_sha256']):
            ap.error('stereo scheduling probe does not match the frozen core')
        graphics_env.update(STAGE4_STEREO_FIRST='1', STAGE1_STEREO_TRACE='1',
                            STAGE4_OCEAN_SPECTRUM_ON_DRAW='0',
                            STAGE4_OCEAN_SPECTRUM_OPTICAL_ONLY='1' if args.pipe_optical_spectrum else '0')
    if args.pipe_offscreen_core_build:
        try:
            offscreen_core = verified_offscreen_core(args.pipe_offscreen_core_build,
                                                    runner.CLOCK/'core-install/lib/libStonefish.so')
        except (OSError, ValueError, KeyError, TypeError) as error:
            ap.error(f'invalid offscreen core build: {error}')
    if build:
        candidate = Path(build['candidate']).resolve()
        if (build.get('passed') is not True or build.get('only_replaced_archive_members')!=['Map.cpp.o']
                or sha256(runner.NATIVE.read_bytes()).hexdigest()!=build.get('baseline_preserved_sha256')
                or sha256(candidate.read_bytes()).hexdigest()!=build.get('candidate_sha256')):
            ap.error('isolated native build provenance does not match the current locked baseline')
        runner.__dict__['STAGE3_NATIVE_LIB_BUILD'] = runner.NATIVE.parents[3]/'build'
        runner.NATIVE = candidate
    if probe_steps:
        folder = HERE.parent/'evidence/phase3/dual-piers-20261212/trials/seed24'
        if args.pillar_retry_direct:
            manifest = (folder.parent/'entry30/direct.json').read_bytes()
            expected = 'dace3f697d942071b064dec883fd4c374d3675c7cbcebde3833797ffcaf6dc73'
        elif args.pillar_image_steps:
            manifest = (folder/'image1.json').read_bytes()
            expected = '7d2d77766f8a621b73f665b1516ac3d50ff84af5e1b4f3e342ecb84e5cf18bfa'
        else:
            manifest = (folder/'match1.json').read_bytes()
            expected = '859e9e26ffc9c100f7cf69b665cc571bf81980159964b13a423f7b89fd970522'
        if sha256(manifest).hexdigest() != expected:
            ap.error('BRISK orientation probe manifest changed')
        probe = json.loads(manifest)
        binary = Path(probe['candidate']).resolve(strict=True)
        if (not build or build['candidate_sha256'] != probe['trial17_sha256']
                or sha256(binary.read_bytes()).hexdigest() != probe['candidate_sha256']):
            ap.error('BRISK orientation probe or parent QR build changed')
        runner.NATIVE = binary
    if args.guarded_sweep:
        manifest = (folder.parent/'visual53/candidate.json').read_bytes()
        proof = json.loads(manifest)
        binary = Path(proof['candidate']).resolve(strict=True)
        if (not proof.get('passed') or proof['parent_sha256'] != probe['candidate_sha256']
                or sha256(binary.read_bytes()).hexdigest() != proof['candidate_sha256']):
            ap.error('guarded visual build or parent changed')
        runner.NATIVE = binary
        trial_dir = folder.parent/'site59/research51/nav-fixed'
        for enabled, name in ((args.b0_highlight_limit, 'highlight'),
                              (args.b0_consensus_review, 'review'),
                              (args.b0_consensus_audit, 'consensus'),
                              (args.b0_tail_trace, 'tail'),
                              (args.b0_reserve, 'reserve')):
            if enabled:
                try:
                    binary, manifest = verified_b0_trial(trial_dir/(name+'.json'), manifest)
                except (OSError, KeyError, ValueError) as exc:
                    ap.error(f'native {name} trial or parent changed ({exc})')
                runner.NATIVE = binary
        if args.b0_live_orbit:
            from native_fls.online import verified_orbit
            binary, manifest = verified_orbit(HERE.parent/'.local/b0-fls-front', trial_dir, manifest)
            runner.NATIVE = binary
        if args.b0_solve_stride != 1:
            trial = folder.parent/'site59/research51/camera-split/candidate.json'
            split = json.loads(trial.read_text())
            binary = Path(split['candidate']).resolve(strict=True)
            if (not split['passed'] or split['parent_sha256'] != proof['candidate_sha256']
                    or sha256(binary.read_bytes()).hexdigest() != split['candidate_sha256']):
                ap.error('split solver or visual parent changed')
            split.update(solve_stride=args.b0_solve_stride, camera_hz=args.b0_camera_hz)
            manifest = json.dumps(split, indent=2).encode()
            runner.NATIVE = binary
    historical = None
    if args.pillar_historical_pnp:
        record = HERE.parent/'evidence/phase3/b0-rank-one-start-anchor-20261212/active-long/live-process.json'
        historical = json.loads(record.read_text())
        binary = Path(historical['exe']).resolve(strict=True)
        if sha256(binary.read_bytes()).hexdigest() != historical['sha256']:
            ap.error('historical B0 PnP binary changed')
        runner.NATIVE = binary
        historical['settings']['STAGE2_B0_PNP_INITIALIZED_ONLY'] = str(int(args.pillar_historical_pnp=='on'))
    spawn_original, config_original = runner.spawn, runner.config_snapshot
    if live_map:
        import yaml
        from run_b0_live_rtabmap import DERIVED, RUNTIME, mapping_jobs, runtime_environment
        from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC
        if not (RUNTIME/'opt/ros/humble/lib/rtabmap_slam/rtabmap').is_file():
            ap.error('the archived RTAB-Map runtime is unavailable')

    def placed_command(label, argv):
        return demo_command(label, argv, args.pipe_native_cpus, args.pipe_aux_cpus, args.pipe_dispatch_on_pair)

    def live_jobs(result, conf):
        jobs = mapping_jobs(result,conf)
        if args.pipe_bay_live_query:
            jobs.update(bay_live_query_jobs(result, actual_start_max_age_ms=args.pipe_bay_live_actual_start_max_age_ms,
                                           observe_demo_tail=bool(args.pipe_demo_paced_build),task_seconds=task_s,
                                           tracking=bay_tracking,
                                           replan_on_native_map=args.pipe_bay_replan_on_native_map,
                                           actual_start_only=args.pipe_bay_realtime_track,
                                           endpoint_clearance=args.pipe_endpoint_clearance,
                                           dispatch_pose=args.pipe_dispatch_pose,
                                           preview_turn=args.pipe_preview_turn))
        if args.flat_avoidance:
            jobs.update(flat_nav2_jobs(result,conf,task_s,rolling=args.flat_swept_clearance,
                                       known_fixture=args.flat_known_fixture))
        if args.t5:
            jobs['t5_current'] = [sys.executable, str(HERE/'t5_current_driver.py'),
                                  str(conf/'condition.yaml'), str(result/'t5_current.jsonl')]
        if args.b1_fiducial_aid:
            jobs['b1_fiducial'] = [sys.executable, str(HERE/'b1_fiducial_aid.py'),
                                   '--board',str(conf/'b1-tag-board.json'),'--scene',str(conf/'robot.scn')]
        return {label: placed_command(label, argv) for label, argv in jobs.items()}

    def config_snapshot(result, options):
        scene, assets, conf = config_original(result, options)
        if camera_720 and not args.pillar_480p_entry:
            apply_demo_stereo(conf, args.pipe_demo_estimator_budget)
        if args.pillar_full_budget:
            apply_pillar_full_budget(conf/'svin2-application.yaml')
        if args.pipe_estimator_360p:
            apply_estimator_resize(conf, 720 if camera_720 else 480)
        if args.t5:
            from t5_current_driver import SOURCE_CONFIG, STAGE1_TOOLS, profile_for

            profile_for(conf/'condition.yaml')
            shutil.copy2(SOURCE_CONFIG, conf/'stage1_T5_source.yaml')
            shutil.copy2(STAGE1_TOOLS/'current_profile.py', conf/'stage1_current_profile.py')
            shutil.copy2(HERE/'t5_current_driver.py', conf/'t5_current_driver.py')
        if args.b1:
            from b1_current_gate import SOURCE_CONFIG, create_weak_demo_snapshot, validate_snapshot

            if args.b1_weak_current_demo:
                create_weak_demo_snapshot(conf)
            else:
                validate_snapshot(conf)
            shutil.copy2(SOURCE_CONFIG, conf/'stage1_B1_source.yaml')
            shutil.copy2(HERE/'b1_current_gate.py', conf/'b1_current_gate.py')
            if args.b1_bench_pinned_prefix:
                provenance = b1_pinned_prefix_provenance(scene, build['candidate_sha256'])
                (conf/'b1-bench-pinned-prefix.json').write_text(json.dumps(provenance,indent=2)+'\n')
            if args.b1_calibrated_trim:
                shutil.copy2(STAGE4/'b1-planar-trim.json',conf/'b1-planar-trim.json')
        if args.cross_pipe:
            install_fixture(scene)
        if args.pipe_floor_look or args.pipe_bay_floor_look:
            install_floor_look_rig(conf/'robot.scn',conf/'svin2-application.yaml')
        if args.pillar_iteration_probe:
            apply_pillar_iteration_probe(conf / 'svin2-application.yaml', steps=probe_steps or 20)
        if args.pipe_b0_bias_prior or args.pillar_gyro_prior:
            apply_b0_bias_prior(conf / 'svin2-application.yaml', gyro_only=args.pillar_gyro_prior)
        if args.pipe_stereo_contrast:
            apply_stereo_contrast(conf / 'svin2-application.yaml')
        if args.pipe_functional_bay:
            install_bay(scene)
        if args.flat_known_fixture:
            from flat_known_fixture import install_known_fixture
            install_known_fixture(scene,textured_backdrop=args.flat_known_textured_backdrop,
                                  **({'tagged_backdrop':True} if args.b1_tagged_backdrop else {}))
        if live_map:
            mapping_config=bay_map_config(
                args.pipe_bay_refresh_stationary_map,
                latest_observation=args.pipe_bay_latest_observation or args.flat_avoidance,
                anchor_latest=args.pipe_anchor_latest)
            if args.flat_known_fixture and args.pipe_track_light_recording:
                # Preserve the actual map messages and calibration in the
                # bag. Only omit stored camera binary blobs from this demo DB.
                mapping_config['/**']['ros__parameters']['Mem/BinDataKept']='false'
            (conf/'rtabmap.yaml').write_text(yaml.safe_dump(mapping_config))
            if args.flat_avoidance:
                from flat_nav2 import planner_config
                (conf/'flat_nav2.yaml').write_text(yaml.safe_dump(planner_config(known_fixture=args.flat_known_fixture)))
            (result/'stage3_observer').mkdir()
            (conf/'rtabmap_commands.json').write_text(json.dumps(live_jobs(result,conf),indent=2)+'\n')
            text = (f'RTAB output: live stereo; Nav2 only: separate declared fixture geometry; {selected} feedback\n'
                    if args.flat_known_fixture else 'Stonefish live stereo and SVIn2 only; no replay or known-map feed\n')
            (conf/'map_source.txt').write_text(text)
            if (RUNTIME.parent/'versions.tsv').is_file():
                shutil.copy2(RUNTIME.parent/'versions.tsv',conf/'rtabmap_versions.tsv')
        if build:
            if historical:
                (conf/'native-build.json').write_text(json.dumps(dict(candidate=str(binary),
                    candidate_sha256=historical['sha256'], settings=historical['settings']),indent=2)+'\n')
            elif probe_steps:
                (conf/'native-build.json').write_bytes(manifest)
                shutil.copy2(args.pipe_full_qr_build,conf/'parent-qr-build.json')
            else:
                shutil.copy2(args.pipe_full_qr_build,conf/'native-build.json')
        if offscreen_core:
            shutil.copy2(args.pipe_offscreen_core_build,conf/'offscreen-core-build.json')
        if paced_simulator:
            shutil.copy2(args.pipe_demo_paced_build,conf/'paced-simulator-build.json')
        if explicit_dispatch:
            schedule = {'native_cpus': sorted(args.pipe_native_cpus or ()),
                        'aux_cpus': sorted(args.pipe_aux_cpus or ()),
                        'router_dispatch_on_pair': args.pipe_dispatch_on_pair,
                        'scope': 'combined live deployment profile, not single-variable evidence'}
            (conf/'live_execution_profile.json').write_text(json.dumps(schedule,indent=2)+'\n')
        if args.pipe_velocity_xy:
            (conf/'b0-velocity-xy.json').write_text(json.dumps(dict(enabled=True))+'\n')
        if args.pipe_depth_pi:
            (conf/'b0-depth-pi.json').write_text(json.dumps(dict(enabled=True,integral_limit=.6,hold_trim=args.pipe_hold_trim,relative_depth=args.pipe_relative_depth))+'\n')
        if stereo_core:
            shutil.copy2(args.pipe_stereo_first_build, conf/'stereo-first-build.json')
        if graphics_env:
            (conf/'graphics_env.json').write_text(json.dumps(graphics_env,indent=2)+'\n')
        filenames = {'contour_multiview_reference.py','contour_survey_reference.py',
                     'run_b0_multiview_survey.py',reference.name}
        if args.pipe_functional_bay:
            filenames.add('pipe_functional_bay.py')
        if args.pipe_bay_live_query or args.flat_avoidance:
            filenames.update(('probe_live_bay_3d.py','export_octomap_leaves.cpp'))
        if args.flat_avoidance:
            filenames.add('flat_nav2.py')
        if args.flat_swept_clearance:
            filenames.add('rolling_flat.py')
        if args.flat_known_fixture:
            filenames.add('flat_known_fixture.py')
        if args.b1_fiducial_aid:
            filenames.add('b1_fiducial_aid.py')
        if args.pipe_bay_approach_brake:
            filenames.add('bay_approach_brake.py')
        if args.pipe_bay_realtime_track:
            filenames.add('live_opti_acoustic_survey_reference.py')
        for filename in sorted(filenames):
            shutil.copy2(HERE / filename, conf / filename)
        if args.rear_pillar:
            shutil.copy2(PHASE2/'pilot.py', conf/'rear-benchmark-base-pilot.py')
        if tracking:
            for filename in ('online_bay_tracking.py','online_plan_handoff.py','import_octomap_leaves.py',
                             'volume_planner.py'):
                shutil.copy2(STAGE4 / filename, conf / filename)
        if args.flat_swept_clearance:
            for filename in ('swept_clearance.py','rolling_motion.py'):
                shutil.copy2(STAGE4 / filename, conf / filename)
        if args.pillar_rings:
            if args.pillar_fls:
                install_sonar(conf/'robot.scn', rate_hz=args.pillar_fls_hz)
                if args.fls_normal_candidate:
                    for name in ('fls_normal_track.py','pillar_range_track.py'):
                        shutil.copy2(HERE/name,conf/name)
                    (conf/'fls-normal-candidate').write_text('diagnostic only, no control feedback\n')
                if args.pillar_corners:
                    corners.install(conf/'robot.scn')
                    shutil.copy2(HERE/'pillar_corner_ranges.py', conf/'pillar_corner_ranges.py')
                    shutil.copy2(corner_manifest, conf/'corner-build.json')
                for filename in ('live_pillar_cloud.py','live_pillar_fusion.py','live_opti_acoustic_cloud.py',
                                 'fls_free.py','probability_map.py','probability_stream.py',
                                 'guarded_stereo_rays.py','stereo_rig.py'):
                    shutil.copy2(HERE/filename, conf/filename)
            (conf/'pillar-rings.json').write_text(json.dumps(dict(seconds=task_s,raw_images_in_bag=args.pillar_record_stereo,
                full_budget=args.pillar_full_budget, sonar_min_run=None if args.pillar_fls else args.pillar_sonar_min_run,
                gyro_prior=args.pillar_gyro_prior, strict_temporal=args.pillar_strict_temporal,
                mapping=('stereo and sample-clock FLS in stage3_odom' if args.pillar_fls
                         else 'live calibrated stereo and admitted poses only')))+'\n')
        if args.pipe_track_light_recording:
            (conf/'tracking_recording_scope.json').write_text(json.dumps(dict(
                scope=('functional tracking proof only; not sensor replay or throughput proof'
                       if tracking else
                       'read-only live mapping proof only; not sensor replay or throughput proof'),
                omitted_ros_topics=RAW_STEREO_IMAGES,
                live_camera_acquisition_changed=False,
                recorded_topics=runner.TOPICS),indent=2)+'\n')
        demo = ''
        if args.pillar_480p_entry:
            demo += 'camera_profile=480p-native\n'
        elif args.pipe_camera_height or args.rear_pillar:
            demo += f'camera_profile=720p-native\ndemo_estimator_budget={int(args.pipe_demo_estimator_budget)}\n'
        if args.rear_pillar:
            recovery = RING_RECOVERY if args.pillar_rings else SIDE_RECOVERY_END_S if args.rear_pillar_side_scan else REAR_RECOVERY_END_S
            if args.site_survey:
                recovery = task_s+35
                shutil.copy2(HERE/'site_survey_reference.py',conf/'site_survey_reference.py')
                if args.sonar_sweep:
                    if args.guarded_sweep:
                        if args.guarded_sweep == 'pipe-return':
                            (conf/'pipe-return-sweep').write_text('pad and pipe from spawn\n')
                        elif args.guarded_sweep == 'perimeter':
                            (conf/'perimeter-sweep').write_text('upper crate and raised pipeline\n')
                        elif args.guarded_sweep == 'crate':
                            (conf/'crate-sweep').write_text('upper sidewalls only\n')
                        elif args.guarded_sweep == 'detour':
                            if args.detour_prescan:
                                (conf/'detour-prescan').touch()
                                if args.detour_offset:
                                    (conf/'detour-offset').touch()
                            (conf/'b0_face_flow').touch()
                            shutil.copy2(HERE/'native_fls/station.py',conf/'station.py')
                            shutil.copy2(HERE/'native_fls/live_detour.py',conf/'live_detour.py')
                        elif args.guarded_sweep == 'approach':
                            (conf/'approach-sweep').write_text('fixed-depth 4 cm/s approach\n')
                        elif args.guarded_sweep == 'pier':
                            (conf/'pier-sweep').write_text('two main pier orbits\n')
                        elif args.guarded_sweep == 'area':
                            (conf/'area-sweep').write_text('perimeter and double orbits\n')
                        elif args.guarded_sweep == 'quick':
                            (conf/'quick-sweep').write_text('two piers only\n')
                        else:
                            shutil.copy2(HERE/'sweep_wall.py',conf/'sweep_wall.py')
                        demo += f'guarded_sweep={args.guarded_sweep}\n'
                    shutil.copy2(HERE/'pillar_range_track.py',conf/'pillar_range_track.py')
                    shutil.copy2(HERE/'sonar_sweep_reference.py',conf/'sonar_sweep_reference.py')
            demo += f'isolated_survey_latest_recovery_s={recovery}\n'
            if args.rear_pillar_side_scan:
                demo += 'side_scan_return=1\n'
            demo += f'angled_two_level_survey={int(args.rear_pillar_angled)}\n'
        if offscreen_core:
            demo += f'offscreen_runtime_marker={OFFSCREEN_MARKER}\n'
        if paced_simulator:
            demo += f'demo_wall_pace={DEMO_PACE:.2f}\nrealtime_performance=false\n'
            if args.pipe_bay_live_query:
                demo += 'demo_query_passive_tail_s=4\n'
        if args.pipe_bay_realtime_track:
            demo += f'original_rate_tracking=true\nsurvey_recovery_deadline_s={ceil(task_s+20.)}\n'
        if args.pillar_iteration_probe:
            demo += 'pillar_iteration_probe=true\n'
            if probe_steps:
                direction = 'image' if args.pillar_image_steps else 'gravity'
                if args.pillar_retry_direct:
                    demo += 'pillar_retry_direct=true\npillar_retry_cap=8\n'
                else:
                    demo += f'pillar_{direction}_steps={probe_steps}\n'
        if args.local_passage_test:
            if args.control_imu_prediction:
                for filename in ('control_prediction.py','b1_fiducial_aid.py'):
                    shutil.copy2(HERE/filename,conf/filename)
                (conf/'control-imu-prediction').touch()
            if args.b0_scan_side:
                (conf/'b0_scan_side').write_text(args.b0_scan_side)
                if args.fls_revisit:
                    (conf/'fls-revisit').touch()
                if args.b0_scan_probe:
                    (conf/'b0_scan_probe').touch()
                shutil.copytree(HERE/'dwb_shadow',conf/'dwb_shadow',ignore=shutil.ignore_patterns('__pycache__'))
                (conf/'b0_stereo_2hz').touch()
            if args.local_dwb:
                shutil.copytree(HERE/'dwb_shadow',conf/'dwb_shadow',ignore=shutil.ignore_patterns('__pycache__'))
                shutil.copy2(args.local_dwb,conf/'dwb_probe')
                for dependency in ('swept_clearance.py','volume_planner.py','pipe_underpass.py'):
                    shutil.copy2(STAGE4/dependency,conf/dependency)
                if args.b0_stereo_2hz:
                    (conf/'b0_stereo_2hz').touch()
                if args.b0_velocity_bias:
                    (conf/'b0_velocity_bias').touch()
                if args.b0_face_flow:
                    (conf/'b0_face_flow').touch()
                if args.b0_renew_probe:
                    (conf/'b0_renew_probe').touch()
                if args.b0_rolling_probe:
                    (conf/'b0_rolling_probe').touch()
                if args.b0_face_track:
                    (conf/'b0_face_track').touch()
                if args.b0_blind_probe:
                    (conf/'b0_blind_probe').touch()
                if args.b0_known_launch:
                    (conf/'declared_launch_box.json').write_text(
                        '[[-0.75,-0.85,-0.65],[1.25,0.85,0.65]]')
            for filename in ('local_passage.py','local_passage_pilot.py','risk_route.py'):
                shutil.copy2(HERE/filename,conf/filename)
            shutil.copy2(STAGE4/'rolling_motion.py',conf/'rolling_motion.py')
        if args.pillar_guard_control:
            shutil.copy2(HERE/'pillar_guard_control.py', conf/'pillar_guard_control.py')
            demo += 'pillar_guard_control=true\n'
        if args.pillar_half_rate:
            demo += f'pillar_wall_pace={args.sweep_pace:.2f}\nrealtime_performance=false\n'
        if poll_bridge:
            demo += 'stereo_readback_poll_hz=240\n'
            shutil.copy2(args.pipe_stereo_poll_build, conf/'stereo-poll-build.json')
        if args.pipe_estimator_360p:
            demo += 'estimator_image_height=360\n'
        if args.rear_pillar:
            demo += f'pillar_estimator={args.pillar_estimator}\n'
        (conf / 'survey-profile.txt').write_text(
            f'feedback={selected}\nseconds={task_s}\nwall_timeout_s={timeout_s}\n'
            f'route={route}\nflags={" ".join(profile)}\n{demo}')
        if args.b0_accel_prior:
            apply_b0_bias_prior(conf/'svin2-application.yaml', accel_only=True)
        if args.b0_five_frames:
            apply_b0_imu_window(conf / 'svin2-application.yaml')
        if args.b0_clahe:
            app=conf/'svin2-application.yaml'
            data=app.read_text()
            if data.count('isCLAHE: false\n')!=1 or 'histogramMethod:' in data:
                raise ValueError('unexpected B0 image processing configuration')
            app.write_text(data.replace('isCLAHE: false\n','histogramMethod: CLAHE\n'))
        if args.b0_no_particles:
            world=conf/'world.scn'
            data=world.read_text()
            if data.count('<particles enabled="true"')!=1:
                raise ValueError('unexpected B0 particle configuration')
            world.write_text(data.replace('<particles enabled="true"','<particles enabled="false"'))
        if args.pillar_fls:
            fls_profile.prepare(conf,runner.TOPICS,corners=args.pillar_corners,hz=args.pillar_fls_hz,
                                live_orbit=args.b0_live_orbit)
            if args.control_imu_prediction or pier_capture:
                fls_profile.configure_imu(conf,args.b0_imu_hz,args.b0_physics_hz)
                if args.b0_camera_hz!=10:
                    fls_profile.configure_stereo(conf,args.b0_camera_hz)
        return scene, assets, conf

    def spawn(log, processes, label, cmd, env=None):
        if (args.control_imu_prediction or pier_capture) and label == 'stonefish':
            if cmd[3] != '100.0':
                raise ValueError('unexpected baseline Stonefish physics rate')
            cmd = [*cmd[:3],str(float(args.b0_physics_hz)),*cmd[4:]]
        if args.pillar_fls and label == 'bag':
            fls_profile.validate_topics(cmd[cmd.index('-o')+2:])
        if args.guarded_sweep and label in ('svin2','router','pilot'):
            env = {**(env or {}), 'STAGE3_GUARDED_SWEEP':args.guarded_sweep,
                   'STAGE2_VIO_WEAK_PRIOR_GATE':'1','STAGE2_SVIN2_MOTION_GUARD':'1'}
        if label == 'bag' and args.pillar_sensor_bag is not None:
            spawn_original(log, processes, 'sensor_bag', pillar_sensor_command(args.pillar_sensor_bag,fls=args.pillar_fls), env)
        if label == 'pilot':
            cmd = list(cmd)
            if Path(cmd[1]).resolve() != PHASE2 / 'pilot.py':
                raise RuntimeError('comparison runner pilot contract changed')
            cmd[1] = str(reference)
            env={**(env or {}), 'STAGE3_FLAT_B1_CURRENT':'1' if args.b1 else '0'}
            env['STAGE3_B0_VELOCITY_XY']='1' if args.pipe_velocity_xy else '0'
            env['STAGE3_B0_RELATIVE_DEPTH']='1' if args.pipe_relative_depth else '0'
            env['STAGE3_B0_HOLD_TRIM']='1' if args.pipe_hold_trim else '0'
            env['STAGE3_LAUNCH_DURATION'] = str(args.b0_launch_duration)
            env['STAGE3_LOCAL_PASSAGE'] = str(out.resolve()) if args.local_passage_test else ''
            env['STAGE3_PILLAR_GUARD_RUN'] = str(out.resolve()) if args.pillar_guard_control else ''
            env['STAGE3_PILLAR_ENTRY_ONLY'] = '1' if args.pillar_480p_entry else '0'
            env['STAGE3_B0_DEPTH_PI']='1' if args.pipe_depth_pi else '0'
            if stereo_core:
                env['STAGE3_TRACE_PILOT_RECEIPT'] = '1'
            if args.rear_pillar:
                env['STAGE3_SONAR_SWEEP'] = '1' if args.sonar_sweep else '0'
                env['STAGE3_SITE_SURVEY'] = '1' if args.site_survey else '0'
                env['STAGE3_REAR_PILOT_SOURCE'] = str(out/'config_snapshot/rear-benchmark-base-pilot.py')
            if args.b1_weak_current_demo:
                env['STAGE3_FLAT_B1_WEAK_DEMO']='1'
        if label == 'svin2' and args.rear_pillar:
            if args.pillar_fls:
                cmd=fls_profile.native_command(cmd,out/'config_snapshot')
                if args.b0_live_orbit:
                    from native_fls.online import ORBIT_ENV
                    env = {**(env or {}), **ORBIT_ENV}
            else:
                cmd = pillar_estimator_command(cmd, args.pillar_estimator, args.pillar_sonar_min_run)
            if args.b0_solve_stride != 1:
                env = {**(env or {}), 'B0_SOLVE_STRIDE':str(args.b0_solve_stride)}
            if historical:
                env = {**(env or {}), **historical['settings']}
        if label == 'svin2' and build:
            env = {**env,'STAGE2_SQRT_FULL_TARGET_QR':'1'}
        if live_map:
            if label == 'bag' or (label=='pilot' and tracking):
                env = {**runtime_environment(RUNTIME), **(env or {})}
            elif label == 'stonefish':
                for name,command in live_jobs(out,out/'config_snapshot').items():
                    spawn_original(log,processes,name,command,runtime_environment(RUNTIME))
        if label == 'stonefish' and args.guarded_sweep=='detour':
            spawn_original(log,processes,'detour_map',
                           [sys.executable,str(HERE/'native_fls/live_detour.py'),str(out.resolve())],{})
        if label == 'stonefish' and args.local_passage_test:
            spawn_original(log,processes,'local_planner',
                           [sys.executable,str(HERE/'local_passage.py'),str(out.resolve())],{})
        if label == 'stonefish' and args.pillar_rings:
            spawn_original(log, processes, 'pillar_cloud', [sys.executable, str(HERE/('live_pillar_fusion.py' if args.pillar_fls else 'live_pillar_cloud.py')),
                           str(out), '--ros-args', '-p', 'use_sim_time:=true'], {})
        if label == 'stonefish' and graphics_env:
            env = {**(env or {}),**graphics_env}
        if label == 'stonefish' and paced_simulator:
            cmd = [str(paced_simulator), *cmd[1:]]
            env = {**(env or {}), 'STAGE4_SIM_WALL_PACE': f'{DEMO_PACE:.3f}'}
        if label == 'stonefish' and poll_bridge:
            cmd = [str(poll_bridge), *cmd[1:]]
            env = {**(env or {}), 'STAGE4_STEREO_POLL_HZ': '240'}
            if args.pillar_half_rate:
                env['STAGE4_SIM_WALL_PACE'] = f'{args.sweep_pace:.3f}'
        if label == 'stonefish' and stereo_core:
            env = {**(env or {}), 'LD_LIBRARY_PATH':f'{stereo_core.parent}:{os.environ["LD_LIBRARY_PATH"]}'}
        if label == 'stonefish' and args.pillar_corners:
            env = {**(env or {}), 'LD_PRELOAD':str(corner_lib)}
        if label == 'stonefish' and offscreen_core:
            # Only the simulator loads the isolated core. Keep nominal rendering and
            # the existing runtime's patched SDL path after the verified core.
            env = {**(env or {}), 'SDL_VIDEODRIVER':'offscreen',
                   'LD_LIBRARY_PATH':f'{offscreen_core.parent}:{os.environ["LD_LIBRARY_PATH"]}'}
        if label == 'svin2':
            cmd = wait_camera_wrap(cmd, ROOT)
        return spawn_original(log, processes, label, placed_command(label, cmd), env)

    runner.spawn, runner.config_snapshot = spawn, config_snapshot
    contacts = CONTACTS + ('pipeline',) if args.cross_pipe else CONTACTS
    if args.pipe_functional_bay:
        contacts += (BAY_CONTACT,)
    if args.flat_known_fixture:
        from flat_known_fixture import KNOWN_CONTACT
        contacts += (KNOWN_CONTACT,)
    if args.flat_known_textured_backdrop:
        from flat_known_fixture import KNOWN_BACKDROP_CONTACT
        contacts += (KNOWN_BACKDROP_CONTACT,)
    runner.TOPICS += ['/inspection/contact/'+x for x in contacts]
    if live_map:
        runner.TOPICS.extend((*DERIVED,OCTOMAP_3D_TOPIC))
    if tracking:
        runner.TOPICS.append('/stage4/live_bay/guidance')
    if args.t5:
        from t5_current_driver import APPLIED_TOPIC, REQUEST_TOPIC

        for topic in (REQUEST_TOPIC, APPLIED_TOPIC):
            if topic not in runner.TOPICS:
                runner.TOPICS.append(topic)
    if args.b1:
        from b1_current_gate import APPLIED_TOPIC, REQUEST_TOPIC

        for topic in (REQUEST_TOPIC, APPLIED_TOPIC):
            if topic not in runner.TOPICS:
                runner.TOPICS.append(topic)
    if args.b1_fiducial_aid:
        runner.TOPICS.extend(('/stage3/b1_fiducial/odometry','/stage3/b1_fiducial/quality'))
    if args.flat_avoidance:
        from flat_nav2 import GRID_TOPIC, KNOWN_GRID_TOPIC, PLAN_TOPIC
        runner.TOPICS.extend((KNOWN_GRID_TOPIC if args.flat_known_fixture else GRID_TOPIC,
                              PLAN_TOPIC,'/global_costmap/costmap_raw'))
        os.environ.update(STAGE3_FLAT_SURVEY='1',STAGE3_FLAT_MAP_MAX_AGE_MS=str(FLAT_MAP_MAX_AGE_MS),
                          STAGE3_FLAT_TRACK_SECS=str(flat_tracking_s),
                          STAGE3_FLAT_SWEPT='1' if args.flat_swept_clearance else '0',
                          STAGE3_FLAT_KNOWN_FIXTURE='1' if args.flat_known_fixture else '0',
                          STAGE3_FLAT_KNOWN_BACKDROP='1' if args.flat_known_textured_backdrop else '0')
    runner.TOPICS = tracking_record_topics(
        runner.TOPICS, args.pipe_track_light_recording or (args.pillar_rings and not args.pillar_record_stereo))
    if args.pillar_fls:
        runner.TOPICS=fls_profile.recording(runner.TOPICS)
        if args.pillar_corners:
            runner.TOPICS.extend(corners.TOPICS.values())
    if args.pillar_record_stereo and not set(RAW_STEREO_IMAGES).issubset(runner.TOPICS):
        raise RuntimeError('raw stereo topics missing from capture profile')
    os.environ.update(STAGE3_CONTOUR_SURVEY='1', STAGE3_MULTIVIEW_SURVEY='1')
    os.environ['STAGE3_B1_FIDUCIAL_AID']='1' if args.b1_fiducial_aid else '0'
    if args.side_pillars:
        os.environ['STAGE3_SIDE_PILLAR_SURVEY']='1'
    if args.rear_pillar:
        os.environ['STAGE3_REAR_PILLAR_SURVEY']='1'
        os.environ['STAGE3_REAR_RINGS']='1' if args.pillar_rings else '0'
        os.environ['STAGE3_REAR_PILLAR_ANGLED']='1' if args.rear_pillar_angled else '0'
        os.environ['STAGE3_REAR_PILLAR_SIDE_SCAN']='1' if args.rear_pillar_side_scan else '0'
    if args.cross_pipe:
        os.environ['STAGE3_CROSS_PIPE_SURVEY']='1'
        os.environ['STAGE3_CROSS_PIPE_EARLY']='1' if args.pipe_early else '0'
        os.environ['STAGE3_CROSS_PIPE_REVISIT']='1' if args.pipe_revisit else '0'
        os.environ['STAGE3_CROSS_PIPE_OBLIQUE']='1' if args.pipe_oblique else '0'
        os.environ['STAGE3_CROSS_PIPE_TIMING']='1' if args.pipe_timing else '0'
        os.environ['STAGE3_CROSS_PIPE_STATIONS']='1' if args.pipe_stations else '0'
        os.environ['STAGE3_CROSS_PIPE_FLOOR_LOOK']='1' if args.pipe_floor_look else '0'
        os.environ['STAGE3_CROSS_PIPE_FUNCTIONAL_BAY']='1' if args.pipe_functional_bay else '0'
        os.environ['STAGE3_CROSS_PIPE_OBSERVED_START']='1' if args.pipe_bay_observed_start else '0'
        os.environ['STAGE3_CROSS_PIPE_APPROACH_BRAKE']='1' if args.pipe_bay_approach_brake else '0'
        os.environ['STAGE3_CROSS_PIPE_ENTRY_COVERAGE']='1' if args.pipe_bay_entry_coverage else '0'
        os.environ['STAGE3_CROSS_PIPE_TRACKING_MAP_MS']=str(args.pipe_bay_live_actual_start_max_age_ms) if bay_tracking else '0'
        os.environ['STAGE3_CROSS_PIPE_TRACKING_SECONDS']=str(tracking_s) if bay_tracking else '0'
        os.environ['STAGE3_CROSS_PIPE_REALTIME_TRACK']='1' if args.pipe_bay_realtime_track else '0'
    sys.argv = [str(SOURCE), case, selected, str(args.sequence), '--domain', str(args.domain), *profile]
    if args.b1:
        return runner.main(allow_rendered_b1=True,allow_b1_fiducial=args.b1_fiducial_aid)
    if args.pillar_fls:
        result = runner.main()
        fls_profile.finish(out)
        return result
    return runner.main(allow_rendered_t5=True) if args.t5 else runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
