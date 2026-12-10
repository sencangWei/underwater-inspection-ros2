"""Run the B0 survey or an opt-in known-scene B1/T5 current comparison."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import sys
from types import ModuleType
from xml.etree import ElementTree as ET

from contour_survey_reference import CONTACTS, PHASE2, ROOT
from contour_multiview_reference import TASK_SECONDS
from pipe_functional_bay import BAY_CONTACT, BAY_ENTRY_COVERAGE_SECONDS, BAY_OBSERVED_START_SECONDS, BAY_SECONDS, install_bay
from run_b0_contour_survey import PROFILE, SOURCE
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


def bay_map_config(refresh_stationary, *, latest_observation=False):
    from run_b0_rtab_rate_replay import config_for

    profile = 'linear-half-2hz-latest' if latest_observation else 'linear-half-2hz'
    config = config_for(profile,octomap_raytrace=True)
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
                        task_seconds=BAY_SECONDS, tracking=False, replan_on_native_map=False):
    common = [sys.executable, str(HERE/'probe_live_bay_3d.py'), '--pilot', str(result/'pilot.jsonl')]
    window = ['--task-seconds', str(task_seconds), *(['--observe-demo-tail'] if observe_demo_tail else [])]
    ros = ['--ros-args', '-p', 'use_sim_time:=true']
    jobs = {'pipe_3d_query': [*common, '--output', str(result/'live_3d_queries.jsonl'), *window, *ros]}
    if actual_start_max_age_ms is not None:
        jobs['pipe_3d_actual_start'] = [*common, '--output', str(result/'live_3d_actual_start.jsonl'), *window,
                                       '--start-from-admitted-pose', '--live-map-max-age-ms',
                                       str(actual_start_max_age_ms), *(['--tracking-guidance'] if tracking else []),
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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--domain', type=int, default=231)
    ap.add_argument('--sequence', type=int, default=1)
    ap.add_argument('--evidence-root', type=Path, default=ROOT/'evidence/phase3',
                    help='existing directory for the run, e.g. a cloud data disk')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--side-pillars', action='store_true', help='record a separate B0 overlapping pillar survey')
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
    ap.add_argument('--pipe-bay-track', action='store_true',
                    help='experimental, paced simulation only: hand fresh native-map setpoints to the survey pilot')
    ap.add_argument('--pipe-bay-track-seconds',type=int,
                    help='tracking-only source-time budget, 5 to 30 s (default 30)')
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
    ap.add_argument('--pipe-offscreen-core-build', type=Path,
                    help='pin the Stage 4 offscreen-loading-only core for live mapping')
    ap.add_argument('--pipe-demo-paced-build', type=Path,
                    help='explicit 0.60x wall-paced live rehearsal, never a realtime performance run')
    ap.add_argument('--pipe-native-cpus', type=demo_cpu_mask,
                    help='assign SVIn2 to comma-separated CPU IDs for native 720p live mapping')
    ap.add_argument('--pipe-aux-cpus', type=demo_cpu_mask,
                    help='assign simulation and all mapping jobs to disjoint comma-separated CPU IDs')
    ap.add_argument('--pipe-dispatch-on-pair', action='store_true',
                    help='enable the Stage 4 immediate exact-pair dispatch policy on the feedback router')
    ap.add_argument('--pipe-display-hz', type=int, choices=(5,20), help='change only diagnostic spectator presentation rate')
    ap.add_argument('--pipe-stereo-readback', choices=('async','sync'),
                    help='compare stereo buffer readback only, with native RGBA retained')
    ap.add_argument('--pipe-full-qr-build', type=Path, help='pin the isolated full-state QR candidate for the early survey')
    args = ap.parse_args()
    live_map = args.pipe_bay_live_map or args.flat_avoidance
    tracking = args.pipe_bay_track or args.flat_avoidance
    if not 1 <= args.domain <= 232 or args.domain in (73, 84, 217, 229, 230):
        ap.error('choose an unused isolated ROS domain')
    if not 1 <= args.sequence <= 99:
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
    if (args.pipe_camera_height or args.pipe_demo_estimator_budget or args.pipe_offscreen_core_build) and not live_map:
        ap.error('720p, demo budget and offscreen options require --pipe-bay-live-map')
    if args.pipe_demo_estimator_budget and args.pipe_camera_height != 720:
        ap.error('--pipe-demo-estimator-budget requires --pipe-camera-height 720')
    if args.pipe_demo_paced_build and not (args.pipe_camera_height == 720 and live_map):
        ap.error('the paced rehearsal requires the explicit native 720p live bay')
    if args.pipe_bay_track and (not args.pipe_bay_approach_brake or not args.pipe_demo_paced_build
                               or args.pipe_bay_live_actual_start_max_age_ms>1500):
        ap.error('tracking requires the paced guarded approach and a map age of at most 1500 ms')
    if args.pipe_bay_track_seconds is not None and (not args.pipe_bay_track or not 5<=args.pipe_bay_track_seconds<=30):
        ap.error('--pipe-bay-track-seconds requires tracking and a duration of 5 to 30 source seconds')
    if args.pipe_bay_replan_on_native_map and not args.pipe_bay_track:
        ap.error('--pipe-bay-replan-on-native-map requires tracking')
    if args.pipe_track_light_recording and not live_map:
        ap.error('--pipe-bay-light-recording requires --pipe-bay-live-map')
    if args.pipe_bay_refresh_stationary_map and not args.pipe_bay_track:
        ap.error('--pipe-bay-refresh-stationary-map requires the tracker proof lane')
    if args.pipe_bay_latest_observation and not live_map:
        ap.error('--pipe-bay-latest-observation requires --pipe-bay-live-map')
    tracking_s=args.pipe_bay_track_seconds or 30
    split_cpus = args.pipe_native_cpus is not None or args.pipe_aux_cpus is not None
    explicit_dispatch = split_cpus or args.pipe_dispatch_on_pair
    if explicit_dispatch and not (args.pipe_camera_height == 720 and live_map):
        ap.error('affinity and pair dispatch require the native 720p live functional bay')
    if split_cpus and (not args.pipe_native_cpus or not args.pipe_aux_cpus
                       or args.pipe_native_cpus & args.pipe_aux_cpus):
        ap.error('provide both non-overlapping --pipe-native-cpus and --pipe-aux-cpus masks')
    if args.pipe_full_qr_build and not (pipe_diagnostic or args.flat_avoidance):
        ap.error('--pipe-full-qr-build is limited to the experimental cross-pipe routes')
    if (args.pipe_display_hz is not None or args.pipe_stereo_readback is not None) and not args.pipe_timing:
        ap.error('pipe graphics settings are limited to the short timing diagnostic')
    build = json.loads(args.pipe_full_qr_build.read_text()) if args.pipe_full_qr_build else None
    stem = ('flat_known_fixture' if args.flat_known_fixture else 'flat_rolling' if args.flat_swept_clearance
            else 'flat_avoidance' if args.flat_avoidance else
            'cross_pipe_survey' if args.cross_pipe else
            'side_pillar_survey' if args.side_pillars else 'multiview_survey')
    evidence_root = args.evidence_root.resolve()
    if not evidence_root.is_dir():
        ap.error('--evidence-root must be an existing directory')
    case = 'B1' if args.b1 else 'T5' if args.t5 else 'B0'
    selected = 'fusion' if args.b1_fiducial_aid else 'svin2'
    profile = comparison_profile(case,args.b1_bench_pinned_prefix)
    out = evidence_root / f'{case}_{selected}_{stem}_{args.sequence:02d}'
    reference = (HERE/'pipe_survey_reference.py' if args.cross_pipe else
                 HERE/'side_pillar_survey_reference.py' if args.side_pillars else REFERENCE)
    task_s = PIPE_SECONDS if args.cross_pipe else SIDE_PILLAR_SECONDS if args.side_pillars else TASK_SECONDS
    timeout_s = 112 if args.cross_pipe else 106 if args.side_pillars else WALL_TIMEOUT
    if args.pipe_demo_paced_build:
        timeout_s /= DEMO_PACE
    route = ('cross-pipe multiview acquisition with an independently scripted reference' if args.cross_pipe else
             'main and side pillars from overlapping right-hand views' if args.side_pillars else
             'east to north face plus shallow and deep pressure targets')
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
    if args.pipe_bay_track:
        route += f', experimental exact-map tracking after the survey, budget={tracking_s}s source time'
        # Count the survey once. The extra margin is for startup and recorder
        # discovery, not for extending the tracker source-time authority.
        timeout_s=max(timeout_s,(task_s+tracking_s)/DEMO_PACE+60.)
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
    if args.pipe_demo_paced_build:
        edits.append((
            '            if args.covariance_target_qr and ',
            f"            if not STAGE3_HAS_RUNTIME_MARKER((out/'run.log').read_text(), 'STAGE4_SIM_WALL_PACE={DEMO_PACE:.3f}'):\n"
            "                summary['completed']=False\n"
            "                raise RuntimeError('requested 0.60x wall pace marker missing')\n"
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
    offscreen_core = None
    paced_simulator = None
    if args.pipe_demo_paced_build:
        try:
            paced_simulator = verified_paced_simulator(args.pipe_demo_paced_build,
                runner.CLOCK/'bridge-install/lib/stonefish_ros2/stonefish_simulator')
        except (OSError, ValueError, KeyError, TypeError) as error:
            ap.error(f'invalid pacing build: {error}')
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
                                           tracking=args.pipe_bay_track,
                                           replan_on_native_map=args.pipe_bay_replan_on_native_map))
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
        if args.pipe_camera_height:
            apply_demo_stereo(conf, args.pipe_demo_estimator_budget)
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
        if args.pipe_functional_bay:
            install_bay(scene)
        if args.flat_known_fixture:
            from flat_known_fixture import install_known_fixture
            install_known_fixture(scene,textured_backdrop=args.flat_known_textured_backdrop,
                                  **({'tagged_backdrop':True} if args.b1_tagged_backdrop else {}))
        if live_map:
            mapping_config=bay_map_config(
                args.pipe_bay_refresh_stationary_map,
                latest_observation=args.pipe_bay_latest_observation or args.flat_avoidance)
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
        for filename in sorted(filenames):
            shutil.copy2(HERE / filename, conf / filename)
        if tracking:
            for filename in ('online_bay_tracking.py','online_plan_handoff.py','import_octomap_leaves.py',
                             'volume_planner.py'):
                shutil.copy2(STAGE4 / filename, conf / filename)
        if args.flat_swept_clearance:
            for filename in ('swept_clearance.py','rolling_motion.py'):
                shutil.copy2(STAGE4 / filename, conf / filename)
        if args.pipe_track_light_recording:
            (conf/'tracking_recording_scope.json').write_text(json.dumps(dict(
                scope=('functional tracking proof only; not sensor replay or throughput proof'
                       if tracking else
                       'read-only live mapping proof only; not sensor replay or throughput proof'),
                omitted_ros_topics=RAW_STEREO_IMAGES,
                live_camera_acquisition_changed=False,
                recorded_topics=runner.TOPICS),indent=2)+'\n')
        demo = ''
        if args.pipe_camera_height:
            demo += f'camera_profile=720p-native\ndemo_estimator_budget={int(args.pipe_demo_estimator_budget)}\n'
        if offscreen_core:
            demo += f'offscreen_runtime_marker={OFFSCREEN_MARKER}\n'
        if paced_simulator:
            demo += f'demo_wall_pace={DEMO_PACE:.2f}\nrealtime_performance=false\n'
            if args.pipe_bay_live_query:
                demo += 'demo_query_passive_tail_s=4\n'
        (conf / 'survey-profile.txt').write_text(
            f'feedback={selected}\nseconds={task_s}\nwall_timeout_s={timeout_s}\n'
            f'route={route}\nflags={" ".join(profile)}\n{demo}')
        return scene, assets, conf

    def spawn(log, processes, label, cmd, env=None):
        if label == 'pilot':
            cmd = list(cmd)
            if Path(cmd[1]).resolve() != PHASE2 / 'pilot.py':
                raise RuntimeError('comparison runner pilot contract changed')
            cmd[1] = str(reference)
            env={**(env or {}), 'STAGE3_FLAT_B1_CURRENT':'1' if args.b1 else '0'}
            if args.b1_weak_current_demo:
                env['STAGE3_FLAT_B1_WEAK_DEMO']='1'
        if label == 'svin2' and build:
            env = {**env,'STAGE2_SQRT_FULL_TARGET_QR':'1'}
        if live_map:
            if label == 'bag' or (label=='pilot' and tracking):
                env = {**runtime_environment(RUNTIME), **(env or {})}
            elif label == 'stonefish':
                for name,command in live_jobs(out,out/'config_snapshot').items():
                    spawn_original(log,processes,name,command,runtime_environment(RUNTIME))
        if label == 'stonefish' and graphics_env:
            env = {**(env or {}),**graphics_env}
        if label == 'stonefish' and paced_simulator:
            cmd = [str(paced_simulator), *cmd[1:]]
            env = {**(env or {}), 'STAGE4_SIM_WALL_PACE': f'{DEMO_PACE:.3f}'}
        if label == 'stonefish' and offscreen_core:
            # Only the simulator loads the isolated core. Keep nominal rendering and
            # the existing runtime's patched SDL path after the verified core.
            env = {**(env or {}), 'SDL_VIDEODRIVER':'offscreen',
                   'LD_LIBRARY_PATH':f'{offscreen_core.parent}:{os.environ["LD_LIBRARY_PATH"]}'}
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
    runner.TOPICS=tracking_record_topics(runner.TOPICS,args.pipe_track_light_recording)
    os.environ.update(STAGE3_CONTOUR_SURVEY='1', STAGE3_MULTIVIEW_SURVEY='1')
    os.environ['STAGE3_B1_FIDUCIAL_AID']='1' if args.b1_fiducial_aid else '0'
    if args.side_pillars:
        os.environ['STAGE3_SIDE_PILLAR_SURVEY']='1'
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
        os.environ['STAGE3_CROSS_PIPE_TRACKING_MAP_MS']=str(args.pipe_bay_live_actual_start_max_age_ms) if args.pipe_bay_track else '0'
        os.environ['STAGE3_CROSS_PIPE_TRACKING_SECONDS']=str(tracking_s) if args.pipe_bay_track else '0'
    sys.argv = [str(SOURCE), case, selected, str(args.sequence), '--domain', str(args.domain), *profile]
    if args.b1:
        return runner.main(allow_rendered_b1=True,allow_b1_fiducial=args.b1_fiducial_aid)
    return runner.main(allow_rendered_t5=True) if args.t5 else runner.main()


if __name__ == '__main__':
    raise SystemExit(main())
