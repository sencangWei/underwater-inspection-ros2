"""Opt-in Stonefish run: live stereo, FLS, SVIn2 and source-labelled cloud map."""

import argparse
from hashlib import sha256
import importlib.util
import json
from math import ceil, isfinite, pi
import os
from pathlib import Path
import shutil
import sys
from xml.etree import ElementTree as ET
from wait_camera import wrap as wait_camera_wrap

import yaml

from fls_profile import FLS_TOPIC, remove_inherited_sensors, prepare, native_command, recording, finish, validate_topics
import industrial_imu
import sonar_hardware
from b0.bringup.runtime_config import load_bringup
from contour_survey_reference import CONTACTS, ROOT
from live_opti_acoustic_survey_reference import RECOVERY_DEADLINE_S
from run_b0_contour_survey import PROFILE, SOURCE
from run_b0_live_rtabmap import DERIVED, PRIVATE_TF, RUNTIME, map_config_for, mapping_jobs, runtime_environment
from run_b0_multiview_survey import apply_demo_stereo, verified_paced_simulator


HERE = Path(__file__).resolve().parent
FLS_LANE = ROOT/'.local/stage2-sample-clock-fls'
OPTICAL_MAP = '/stage3/map/cloud_map'
LIVE_MAP = '/stage3/opti_acoustic/cloud_map'
STATUS = '/stage3/opti_acoustic/status'
RECORD = (FLS_TOPIC, OPTICAL_MAP, LIVE_MAP, '/stage3/opti_acoustic/acoustic_map', STATUS)
ECHO_POSE_GRAPH_TF_TOPIC = '/stage3/echo_pose_graph/map_to_odom'
RTAB_TF_TOPIC = '/stage3/rtab_tf'
LIVE_MAP_TF_TOPIC = '/stage3/live_tf'
X_HOLD_REPLAY_SETTINGS = dict(STAGE2_VIO_FIXED_SEED='1', STAGE2_B0_FIXED_ITERATION_BUDGET='1',
                              STAGE2_VIO_SOLVER_TRACE='1', STAGE2_VIO_STATE_TRACE='1',
                              STAGE2_SONAR_FACTOR_TRACE='1', STAGE2_VISUAL_ASSOCIATION_TRACE='1',
                              STAGE2_B0_ASSOC_SINGLE_MATCHER='1', STAGE2_B0_BRISK_IMAGE_ORIENTATION='1')


def install_sonar(path, *, rate_hz=6):
    tree = ET.parse(path)
    robot = tree.find('./robot')
    if robot is None or robot.find("./sensor[@name='optical_acoustic_fls']") is not None:
        raise ValueError('expected an unmodified B0 robot sensor configuration')
    remove_inherited_sensors(robot)
    sonar = ET.SubElement(robot, 'sensor', name='optical_acoustic_fls', type='fls', rate=str(rate_hz))
    ET.SubElement(sonar, 'specs', beams='128', bins='256', horizontal_fov='90', vertical_fov='.8')
    ET.SubElement(sonar, 'settings', range_min='.3', range_max='6', gain='1.1')
    ET.SubElement(sonar, 'noise', multiplicative='.01', additive='.005')
    # This diagnostic uses the unchanged box-facing pilot, so the narrow
    # elevation fan faces forward. It is not the final starboard mounting.
    ET.SubElement(sonar, 'origin', xyz='.24 0 .04', rpy=f'0 {-pi/3} {-pi}')
    ET.SubElement(sonar, 'link', name='base_link')
    ET.SubElement(sonar, 'ros_publisher', topic=FLS_TOPIC.removesuffix('/image'))
    tree.write(path, encoding='utf-8', xml_declaration=True)


def native_candidate(path, nominal):
    data = json.loads(path.read_text())
    candidate = Path(data['candidate']).resolve()
    if (not data['passed'] or data['only_replaced_archive_members']!=['Map.cpp.o']
            or sha256(nominal.read_bytes()).hexdigest()!=data['baseline_preserved_sha256']
            or sha256(candidate.read_bytes()).hexdigest()!=data['candidate_sha256']):
        raise ValueError('isolated SVIn2 provenance did not match')
    return candidate


def x_hold_replay_candidate(path, full_qr):
    data = json.loads(path.read_text())
    candidate = Path(data['candidate']).resolve()
    if (data['passed'] is not True or data['only_replaced_archive_members'] != ['Frontend.cpp.o']
            or data['full_qr_parent_sha256'] != sha256(full_qr.read_bytes()).hexdigest()
            or not data.get('one_matcher_parent_sha256')
            or data['environment'].get('STAGE2_B0_ABSOLUTE_FINGERPRINT') != '1'
            or sha256(candidate.read_bytes()).hexdigest() != data['candidate_sha256']):
        raise ValueError('X-hold replay build provenance did not match its full-QR parent')
    return candidate


GLOBAL_MAP_BACKENDS = ('visual_rtab', 'sonar_graph')


def profile_for_capability(capability):
    """Return the unique YAML layout profile declaring ``capability``."""
    matches = [name for name in sonar_hardware.PROFILES
               if sonar_hardware.profile_capabilities(name).get(capability)]
    if len(matches) != 1:
        raise ValueError(
            f'expected exactly one sonar profile with capability {capability!r}, got {matches}')
    return matches[0]


def resolve_global_map_backend(options):
    """Apply the selected backend preset without changing visual_rtab defaults."""
    if options.global_map_backend == 'sonar_graph':
        options.echo_pose_graph = True
        options.echo_pose_graph_feedback = True
        if options.echo_pose_graph_rtab_links is None:
            options.echo_pose_graph_rtab_links = True
        if sonar_hardware.layout_for(options.sonar_profile).omniscan:
            options.echo_pose_graph_omni_scans = True
        if options.map_fusion_echo_weight is None:
            # Clear-water blind goal/round-trip: RTAB visual loop correction is
            # much more accurate than the Echo pose graph; keep Echo for map/
            # links but do not let it pull the pilot map->odom correction.
            options.map_fusion_echo_weight = (
                0.0 if getattr(options, 'blind_goal', None) is not None else 1.0)
        # Turbid-water drift is larger than the clear-water default loop gate:
        # allow 0.30 m / 0.15 rad loop innovations and use ICP loop yaw.
        if options.echo_loop_yaw is None:
            options.echo_loop_yaw = True
        if options.echo_loop_max_translation_correction_m is None:
            options.echo_loop_max_translation_correction_m = 0.30
        if options.echo_loop_max_rotation_correction_rad is None:
            options.echo_loop_max_rotation_correction_rad = 0.15
        # Fall back to RTAB when acoustic corrections stop updating for 10 s,
        # and allow a wider RTAB node timestamp window for user-closure links.
        if options.map_fusion_echo_hold_timeout_s is None:
            options.map_fusion_echo_hold_timeout_s = 10.0
        if options.echo_rtab_node_tolerance_s is None:
            options.echo_rtab_node_tolerance_s = 0.60
        if options.echo_rtab_link_min_interval_s is None:
            options.echo_rtab_link_min_interval_s = (
                5.0 if getattr(options, 'blind_round_trip', False) else 2.0)
        if getattr(options, 'echo_loop_max_candidates', None) is None:
            options.echo_loop_max_candidates = 24
        if options.rtabmap_omp_threads is None:
            options.rtabmap_omp_threads = (
                2 if getattr(options, 'blind_round_trip', False) else 4)
        # Short blind routes spend long periods holding; mm-scale threshold
        # keeps RTAB nodes in WM so Echo hold loops can add user closures.
        if options.rtabmap_linear_update is None:
            options.rtabmap_linear_update = 0.001
    elif options.map_fusion_echo_weight is None:
        options.map_fusion_echo_weight = 0.5
    blind = getattr(options, 'blind_goal', None) is not None
    if blind and getattr(options, 'rtabmap_max_nodes', None) is None:
        # Cap online global-map reassembly to the nearest nodes: RTAB-Map's
        # global map rebuild after loop optimizations is otherwise seconds
        # long with 300+ nodes and stalls SVIn2 feedback.
        options.rtabmap_max_nodes = 60
    if blind and getattr(options, 'rtabmap_map_always_update', None) is None:
        # Rebuilding the latest-frame local grid on every map update doubles
        # RTAB CPU load without helping octomap freshness enough.
        options.rtabmap_map_always_update = False
    if blind and getattr(options, 'rtabmap_update_error', None) is None:
        # Loop-closure pose shifts below 5 cm need not force a full map
        # reassembly (default 1 cm triggered 2-3 s map-update stalls).
        options.rtabmap_update_error = 0.05
    if getattr(options, 'nav_robot_radius', None) is None:
        options.nav_robot_radius = 0.55 if blind else 0.20
    if getattr(options, 'nav_inflation_radius', None) is None:
        options.nav_inflation_radius = 0.65 if blind else 0.40
    if getattr(options, 'nav_replanner_clearance', None) is None:
        options.nav_replanner_clearance = 0.55 if blind else 0.30
    return options


def write_blind_planning_volume(directory, base_map, *, min_depth=1.5,
                                max_depth=3.5, depth_pad=0.6):
    """Extrude the blind-goal 2D free/no-go prior into a 3D local_ned planning volume."""
    import numpy as np
    b = np.load(base_map)
    grid = np.asarray(b['grid'], dtype=np.int8)
    res = float(b['resolution'])
    origin = np.asarray(b['origin'][:2], dtype=float)
    if not (0 < res <= 0.5) or min_depth <= 0 or max_depth <= min_depth:
        raise ValueError('invalid blind planning volume dimensions')
    zlo = max(0.0, float(min_depth) - float(depth_pad))
    zhi = float(max_depth) + float(depth_pad)
    nz = max(1, int(np.ceil((zhi - zlo) / res)))
    # Base grid rows increase with stage3_map y; local_ned y = -stage y.
    grid_rev = grid[::-1]
    vox = np.where(grid_rev.T[:, :, None] == 0, 0, 1).astype(np.int8)
    vox = np.repeat(vox, nz, axis=2)
    # Row 0 of the NED volume is the last stage3_map row: its centre sits at
    # -(origin_y + (height - 0.5) * res), so the outer corner has no half-cell bias.
    origin_y = -(origin[1] + grid.shape[0] * res)
    volume_path = Path(directory) / 'planning_volume.npz'
    np.savez_compressed(
        volume_path, voxels=vox,
        origin_ned_m=np.array([origin[0], origin_y, zlo], dtype=np.float64),
        resolution_m=res, frame='local_ned',
        source='blind-goal 2D free/no-go prior extruded in depth band')
    return volume_path


def write_blind_goal_assets(directory, goal, *, resolution=0.06, margin=6.0,
                            round_trip=False):
    """Write a free-prior base map and single-goal initial path for blind mode."""
    import numpy as np

    gx, gy = float(goal[0]), float(goal[1])
    res, pad = float(resolution), float(margin)
    if not (isfinite(gx) and isfinite(gy) and isfinite(res) and isfinite(pad)):
        raise ValueError('blind goal, resolution and margin must be finite')
    if not 0.0 < res <= 0.5 or pad <= 0.0:
        raise ValueError('blind goal requires 0 < resolution <= 0.5 and margin > 0')
    min_x = min(0.0, gx) - pad
    max_x = max(0.0, gx) + pad
    min_y = min(0.0, gy) - pad
    max_y = max(0.0, gy) + pad
    width = max(2, int(ceil((max_x - min_x) / res)))
    height = max(2, int(ceil((max_y - min_y) / res)))
    if width * height > 4_000_000:
        raise ValueError('blind navigation bounds are too large')
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    base_path = directory / 'base_map.npz'
    path_path = directory / 'initial_path.json'
    grid = np.zeros((height, width), dtype=np.int8)
    from live_opti_acoustic_box_loop import (
        BOX_CENTER, BOX_HALF_WIDTH, MAIN_PILLAR, SIDE_PILLAR)
    xx = min_x + (np.arange(width) + 0.5) * res
    yy = min_y + (np.arange(height) + 0.5) * res
    stage_x, stage_y = np.meshgrid(xx, yy)
    local_x, local_y = stage_x, -stage_y
    dx = np.maximum(0.0, np.abs(local_x - BOX_CENTER[0]) - BOX_HALF_WIDTH)
    dy = np.maximum(0.0, np.abs(local_y - BOX_CENTER[1]) - BOX_HALF_WIDTH)
    # Add a 0.35 m tracking/control buffer outside the pilot's hard corridor.
    exclusion = np.hypot(dx, dy) < 0.45 + 0.35
    exclusion |= np.hypot(local_x - MAIN_PILLAR[0], local_y - MAIN_PILLAR[1]) < 1.20 + 0.35
    exclusion |= np.hypot(local_x - SIDE_PILLAR[0], local_y - SIDE_PILLAR[1]) < 1.00 + 0.35
    grid[exclusion] = 100
    np.savez(base_path, grid=grid,
             resolution=res, origin=np.array([min_x, min_y, 0.0], dtype=float),
             frame='stage3_map')
    doc = {'frame': 'stage3_map', 'blind_goal': True, 'path_xy': [[gx, gy]]}
    if round_trip:
        doc['goals'] = [[gx, gy], [0.0, 0.0]]
        doc['round_trip'] = True
    path_path.write_text(json.dumps(doc, indent=2) + '\n')
    return base_path, path_path


def apply_water_jerlov(conf, jerlov):
    """Override only the snapshot water Jerlov coefficient (None leaves B0 0.10)."""
    if jerlov is None:
        return
    value = float(jerlov)
    if not 0.0 <= value <= 1.0:
        raise ValueError('water jerlov must be in [0, 1]')
    world = Path(conf) / 'world.scn'
    tree = ET.parse(world)
    water = tree.getroot().find('./environment/ocean/water')
    if water is None:
        raise ValueError('world.scn has no environment/ocean/water element')
    water.set('jerlov', f'{value:g}')
    tree.write(world, encoding='utf-8', xml_declaration=True)
    cond_path = Path(conf) / 'condition.yaml'
    cond = yaml.safe_load(cond_path.read_text())
    cond['jerlov'] = value
    cond['water_override'] = {'base_case': cond.get('case'), 'jerlov': value}
    cond_path.write_text(yaml.safe_dump(cond, sort_keys=False, allow_unicode=True))


def disable_water_particles(conf):
    """Disable Stonefish ocean particles in the snapshot world scene."""
    world = Path(conf) / 'world.scn'
    tree = ET.parse(world)
    particles = tree.getroot().find('./environment/ocean/particles')
    if particles is None:
        raise ValueError('world.scn has no environment/ocean/particles element')
    particles.set('enabled', 'false')
    tree.write(world, encoding='utf-8', xml_declaration=True)


def image_release_helper(native):
    # Keep historical builds paired with their original camera launcher.
    release = ROOT/'.local/releases/svin2-img1230'
    if native != release/'okvis_node':
        return None
    helper = release/'wait_camera_exec.py'
    for path, expected in (
            (native, '21767749b47fc13090c974a7d21844ad3818987fd61395fc25f690a03b32f91b'),
            (helper, '0156876ee5641b4b7988b1eaa1c607b82032409054803806d7524f480f1a66ff')):
        if not path.is_file() or sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError(f'missing or mismatched SVIn2 release file: {path}')
    return helper


def configure_live_sensors(conf, *, enhanced=True):
    # Keep the simulated cameras and SVIn2 intrinsics at the same native raster.
    apply_demo_stereo(conf, budget=False)
    industrial_imu.configure(conf)
    if enhanced:
        app = Path(conf)/'svin2-application.yaml'
        data = app.read_text()
        if data.count('isCLAHE: false') != 1:
            raise ValueError('unexpected histogram baseline')
        app.write_text(data.replace('isCLAHE: false', 'histogramMethod: CLAHE'))


def enable_imu_propagated_state(conf):
    """Publish IMU-propagated SVIn2 state at IMU rate with covariance snapshot."""
    app = Path(conf) / 'svin2-application.yaml'
    text = app.read_text()
    if text.count('  publishImuPropagatedState: false\n') != 1:
        raise ValueError('unexpected publishImuPropagatedState before override')
    app.write_text(text.replace('  publishImuPropagatedState: false\n',
                                '  publishImuPropagatedState: true\n'))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output', type=Path)
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--pace-build', type=Path)
    ap.add_argument('--full-qr-build', type=Path)
    ap.add_argument('--x-hold-replay-build', type=Path, help='validated deterministic VIO build, only on the raw B0 X-hold route')
    ap.add_argument('--focus-wall-pace', type=float, help='isolated raw capture simulated seconds per wall second')
    ap.add_argument('--native-bin', type=Path, help='replace the SVIn2 executable for an explicit experiment')
    ap.add_argument('--octomap-raytracing', action='store_true', help='enable OctoMap free-space ray tracing for clearing')
    ap.add_argument('--moving-obstacle', action='store_true', help='enable the animated moving obstacle crossing in front of B0')
    ap.add_argument('--moving-crossing', type=str, default=None,
                    help="with --moving-obstacle: world-frame crossing 'x,y0,y1,t1,t2'")
    ap.add_argument('--record-truth', action='store_true', help='record /bluerov2/odometry only for offline post-run map scoring')
    ap.add_argument('--fls-safety', action='store_true', help='reactive FLS proximity guard: back off when nearest echo is too close')
    ap.add_argument('--fls-safety-trigger', type=float, default=None, help='override FLS safety trigger distance m')
    ap.add_argument('--fls-safety-clear', type=float, default=None, help='override FLS safety clear distance m')
    ap.add_argument('--imu-profile', choices=('industrial', 'legacy'), default='industrial', help='simulated IMU profile: industrial ADIS16495-class (default) or legacy generic white-noise IMU')
    ap.add_argument('--bringup', default='sim_b0',
                    help='bringup profile: name in configs/bringup/ or a YAML path (default sim_b0)')
    ap.add_argument('--sonar-profile', choices=sonar_hardware.PROFILES, default=None,
                    help='simulated sonar layout profile from configs/sensors '
                         '(default: bringup default_sonar_profile)')
    ap.add_argument('--global-map-backend', choices=GLOBAL_MAP_BACKENDS, default='visual_rtab',
                    help='global map backend preset (default visual_rtab keeps the existing RTAB visual main graph; '
                         'sonar_graph enables the acoustic-primary preset: Echo/Omni loops, feedback, RTAB user links and Echo-only fusion weight)')
    ap.add_argument('--water-jerlov', type=float, default=None,
                    help='override scene water Jerlov coefficient for an isolated turbidity run '
                         '(e.g. 0.20 reference turbid, 0.35 heavy turbid; default keeps scene B0 0.10)')
    ap.add_argument('--no-water-particles', action='store_true',
                    help='disable Stonefish ocean particles in the snapshot world scene')
    ap.add_argument('--sonar-factors', choices=('on','map','echo-scan','off'), default='on',
                    help='SVIn2 sonar aiding (default on = restored SonarError Echo range factor; map = Echo+Omniscan3D map-plane factors; echo-scan = Echo range factor + full Echo 2D scan-to-map geometry factors; off for A/B)')
    ap.add_argument('--echo-shadow', action='store_true',
                    help='run the new b0 Echo subscription adapter in shadow mode alongside the legacy cloud node; writes echo_shadow.jsonl/summary')
    ap.add_argument('--echo-scan-source', choices=('image', 'scan'), default='image',
                    help='online Echo mapping consumer input: image = legacy Stonefish Echo Image (default), scan = canonical b0_msgs/SonarScan topic')
    ap.add_argument('--sonar-scan-topics', action='store_true',
                    help='online mapping cloud consumes canonical b0_msgs/SonarScan topics for every sonar '
                         '(forward FLS + OmniScan3D) instead of raw Stonefish images; starts the adapter publishers')
    ap.add_argument('--echo-sonar-source', choices=('image', 'scan'), default='image',
                    help='SVIn2 Echo sonar consumer input: image = legacy raw Echo Image (default), scan = canonical b0_msgs/SonarScan topic (starts Echo producer)')
    ap.add_argument('--echo-scan-consumer', action='store_true',
                    help='with --echo-shadow, also run the b0_msgs/SonarScan consumer node and record its trace/summary')
    ap.add_argument('--echo-pose-graph', action='store_true',
                    help='enable unified stage3_map frame: run Echo pose graph + fuse its map->odom with RTAB-Map for mapping/Nav2/planning (no pilot feedback yet)')
    ap.add_argument('--echo-pose-graph-feedback', action='store_true',
                    help='feed the unified stage3_map->stage3_odom correction into pilot admitted pose (implies --echo-pose-graph)')
    ap.add_argument('--echo-pose-graph-rtab-links', action=argparse.BooleanOptionalAction, default=None,
                    help='add verified Echo acoustic loop closures into the RTAB-Map pose graph via add_link (implies --echo-pose-graph; sonar_graph preset enables; --no-echo-pose-graph-rtab-links disables for A/B)')
    ap.add_argument('--echo-pose-graph-omni-scans', action='store_true',
                    help='merge standard Omniscan3D port/stbd scans into the Echo keyframe pose graph '
                         '(implies --echo-pose-graph; requires a sonar profile with Omniscan3D sensors)')
    ap.add_argument('--echo-relocalization', action='store_true',
                    help='enable global Echo scan-to-map relocalization in echo_pose_graph')
    ap.add_argument('--echo-loop-yaw', action=argparse.BooleanOptionalAction, default=None,
                    help='use acoustic ICP loop yaw corrections (sonar_graph preset enables; visual_rtab leaves default off)')
    ap.add_argument('--echo-loop-max-translation-correction-m', type=float, default=None,
                    help='override maximum accepted acoustic loop translation innovation (sonar_graph preset 0.30 m)')
    ap.add_argument('--echo-loop-max-rotation-correction-rad', type=float, default=None,
                    help='override maximum accepted acoustic loop yaw innovation (sonar_graph preset 0.15 rad)')
    ap.add_argument('--echo-min-intensity', type=float, default=None,
                    help='override Echo/Omni point minimum intensity (default 30)')
    ap.add_argument('--echo-loop-max-yaw-diff-deg', type=float, default=None,
                    help='override Echo loop candidate max raw yaw difference in degrees (default 75)')
    ap.add_argument('--echo-loop-max-candidates', type=int, default=None,
                    help='cap Echo ICP loop candidates per keyframe (sonar_graph preset 24)')
    ap.add_argument('--map-fusion-echo-hold-timeout-s', type=float, default=None,
                    help='fallback to RTAB when Echo correction has not updated for this many seconds (sonar_graph preset 10 s; default off)')
    ap.add_argument('--echo-rtab-node-tolerance-s', type=float, default=None,
                    help='RTAB node timestamp matching tolerance for acoustic user-closure links (sonar_graph preset 0.60 s)')
    ap.add_argument('--echo-rtab-link-min-interval-s', type=float, default=None,
                    help='minimum interval between Echo to RTAB user-closure requests (sonar_graph preset 2.0 s)')
    ap.add_argument('--map-fusion-echo-weight', type=float, default=None,
                    help='weight of Echo map->odom in unified stage3_map fusion (0=RTAB only, 1=Echo only; default 0.5 for visual_rtab, 1.0 for sonar_graph)')
    ap.add_argument('--echo-scan-sigma', type=float, default=0.5,
                    help='standard deviation m for Echo full-scan map-plane factors (default 0.5)')
    ap.add_argument('--echo-scan-voxel', type=float, default=0.12,
                    help='voxel size m for Echo full-scan map-plane factors (default 0.12)')
    ap.add_argument('--echo-scan-max-age', type=float, default=2.0,
                    help='map point max age s for Echo full-scan map-plane factors (default 2.0)')
    ap.add_argument('--fls-rate', type=int, default=None, help='override legacy FLS publication rate Hz (default 20 with --native-fls-orbit, otherwise 6)')
    ap.add_argument('--native-fls-orbit', action='store_true',
                    help='restore legacy native FLS adaptive orbit factor (forces legacy profile, 20 Hz FLS and b0-fls-front binary)')
    ap.add_argument('--native-echo-sonar', action='store_true',
                    help='explicit alias for the restored SVIn2 SonarError measurement factor using Echo beams (same as --sonar-factors on)')
    ap.add_argument('--covariance-calibration', choices=('calibrated','raw'), default='calibrated',
                    help='SVIn2 pose covariance forwarded to planners: drift-aware calibrated (default) or raw local marginal')
    ap.add_argument('--rtab-pose-feedback', action='store_true', help='feed RTAB-Map map->odom correction back into pilot pose')
    ap.add_argument('--rtabmap-memory-thr', type=int, default=100, help='RTAB-Map Rtabmap/MemoryThr: max working-memory nodes (0=unlimited; default 100)')
    ap.add_argument('--rtabmap-time-thr', type=float, default=150.0, help='RTAB-Map Rtabmap/TimeThr ms: max map update time before moving nodes to LTM (0=unlimited)')
    ap.add_argument('--rtabmap-linear-update', type=float, default=None, help='RTAB-Map RGBD/LinearUpdate (m); override profile threshold when set')
    ap.add_argument('--rtabmap-detection-rate', type=float, default=None, help='RTAB-Map Rtabmap/DetectionRate Hz override (default 2)')
    ap.add_argument('--rtabmap-max-nodes', type=int, default=None,
                    help='RTAB-Map GridGlobal/MaxNodes: nearest nodes used to assemble live global map (0=all)')
    ap.add_argument('--rtabmap-update-error', type=float, default=None,
                    help='RTAB-Map GridGlobal/UpdateError pose-change threshold for full map rebuild (m)')
    ap.add_argument('--svin2-imu-propagated-state', action=argparse.BooleanOptionalAction,
                    default=True,
                    help='publish SVIn2 IMU-propagated state at IMU rate with covariance snapshot (default on for Echo profile)')
    ap.add_argument('--rtabmap-map-always-update', action=argparse.BooleanOptionalAction,
                    default=None, help='RTAB-Map map_always_update override (default true)')
    ap.add_argument('--rtabmap-omp-threads', type=int, default=None, help='OMP_NUM_THREADS for RTAB-Map process (default 4)')
    ap.add_argument('--cpu-isolate', action='store_true', help='pin RTAB-Map away from pilot/router/clock CPUs with taskset')
    ap.add_argument('--crate-texture-control', action='store_true', help='box loop only: add fixed crate texture positive control')
    ap.add_argument('--loop-optimize-max-error', type=float, default=6.0, help='RTAB-Map RGBD/OptimizeMaxError (default 6.0 after textured positive-control and untextured false-loop checks)')
    routes = ap.add_mutually_exclusive_group()
    routes.add_argument('--box-loop', action='store_true',help='opt-in full two-depth B0 box sweep')
    routes.add_argument('--long-loop', action='store_true',help='opt-in 30-minute continuous B0 box orbit for long-run stability')
    ap.add_argument('--long-loop-seconds', type=float, default=None, help='override duration for --long-loop (seconds; default 1800)')
    ap.add_argument('--long-loop-outward', action='store_true', help='long loop only: alias for --long-loop-facing out')
    ap.add_argument('--long-loop-facing', choices=('in','diag','tan','outdiag','out'), default=None, help='long loop camera facing: in/diag/tan/outdiag/out')
    ap.add_argument('--long-loop-pillar', action='store_true', help='long loop orbit around textured main pillar instead of box')
    ap.add_argument('--nav-path', type=Path, default=None, help='follow a saved Nav2 path_xy JSON on the live map')
    ap.add_argument('--checked-launch', action='store_true',
                    help='Stonefish only: verify a fixed local start region for --unknown-goal')
    routes.add_argument('--unknown-goal', nargs=2, type=float, metavar=('X', 'Y'),
                        help='simulation only: local stage3_odom XY, current observations only')
    ap.add_argument('--blind-goal', nargs=2, type=float, metavar=('X', 'Y'), default=None,
                    help='one-command online mapping navigation goal in stage3_map (m): '
                         'maps while navigating, routes online with Nav2, then latches and holds at arrival')
    ap.add_argument('--blind-round-trip', action='store_true',
                    help='with --blind-goal, navigate to goal then return to the start point')
    ap.add_argument('--rtab-stereo-median-kernel', type=int, default=0,
                    help='optional median filter kernel for RTAB-only stereo images (0=off)')
    ap.add_argument('--blind-goal-margin-m', type=float, default=6.0,
                    help='blind goal free-prior navigation bounds margin around start/goal (default 6 m)')
    ap.add_argument('--blind-goal-resolution-m', type=float, default=0.06,
                    help='blind goal synthetic base-map resolution (default 0.06 m)')
    ap.add_argument('--nav-replan', action='store_true', help='replan the nav path online from live RTAB grid + base map')
    ap.add_argument('--nav-base-map', type=Path, default=None, help='base stitched_octomap_grid.npz for live nav replanning')
    ap.add_argument('--nav-seconds', type=float, default=None, help='override navigation task duration seconds')
    ap.add_argument('--nav-online', action='store_true', help='use an online Nav2 planner loop for live replanning')
    ap.add_argument('--wide-survey', action='store_true', help='wide-area multi-target survey loop')
    ap.add_argument('--wide-dense', action='store_true', help='wide survey: add an inset second loop for denser coverage')
    ap.add_argument('--wide-expand', action='store_true', help='wide survey: expanded outer perimeter route')
    ap.add_argument('--wide-lanes', action='store_true', help='wide survey: serpentine lane coverage route')
    ap.add_argument('--wide-multidepth', action='store_true', help='wide survey: smoothly vary depth between two layers')
    ap.add_argument('--wide-multiangle', action='store_true', help='wide survey: sweep camera angle around textured cluster')
    ap.add_argument('--wide-speed', type=float, default=None, help='wide survey speed m/s')
    ap.add_argument('--wide-second-branch', action='store_true', help='wide survey: add a southern branch around the main pillar')
    ap.add_argument('--wide-full-scan', action='store_true', help='wide survey: stationary 360-degree station scans along the southern branch')
    ap.add_argument('--wide-segmented', action='store_true', help='wide survey: dwell stationary and sweep small yaw/depth angles')
    ap.add_argument('--wide-blind-corridor', action='store_true',
                    help='wide survey: 360-degree depth-swept station scans along the blind-goal corridor')
    ap.add_argument('--manual', action='store_true',
                    help='live manual driving: pilot reads /manual/command; with --blind-goal the web can hand over via /manual/auto')
    ap.add_argument('--manual-seconds', type=float, default=None,
                    help='override the manual task duration in seconds (default 600)')
    ap.add_argument('--wide-depth-sweep', type=float, default=None, help='wide survey segmented depth sweep amplitude m')
    ap.add_argument('--nav-online-period', type=float, default=0.0, help='periodic online Nav2 replan interval seconds (0=only on block)')
    ap.add_argument('--nav-no-live-overlay', action='store_true', help='online Nav2: use base map only, without live 2D obstacle overlay')
    ap.add_argument('--nav-base-fallback-failures', type=int, default=0,
                    help='online Nav2: after this many consecutive planning failures, fallback to base-map-only planning (0=off)')
    ap.add_argument('--nav-live-3d-slab', action='store_true', help='online Nav2: overlay live 3D OctoMap slab obstacles')
    ap.add_argument('--nav-volume', type=Path, default=None, help='wide_04 3D planning volume for path depth profile')
    ap.add_argument('--nav-planner-3d', action='store_true',
                    help='online replanner: joint 3-D A* over the planning volume instead of 2-D Nav2 path + depth-profile DP')
    ap.add_argument('--nav-planner-3d-period', type=float, default=5.0,
                    help='planner-3d replan interval seconds')
    ap.add_argument('--nav-robot-radius', type=float, default=None, help='online Nav2 costmap robot_radius (default 0.20; blind-goal preset 0.10)')
    ap.add_argument('--nav-inflation-radius', type=float, default=None, help='online Nav2 inflation radius (default 0.40; blind-goal preset 0.30)')
    ap.add_argument('--nav-replanner-clearance', type=float, default=None, help='replanner map clearance check m (default 0.30; blind-goal preset 0.20)')
    ap.add_argument('--nav-static-filter-voxels', type=int, default=2, help='online Nav2 3D slab static filter dilation in voxels')
    ap.add_argument('--nav-slab-confirm-frames', type=int, default=2, help='minimum recent slab frames a dynamic cell must appear in before blocking')
    ap.add_argument('--nav-slab-window-frames', type=int, default=4, help='number of recent slab frames in temporal consistency window')
    ap.add_argument('--nav-slab-min-cell-leaves', type=int, default=3, help='online Nav2 3D slab minimum projected leaves per 2-D cell')
    ap.add_argument('--nav-slab-pose-ignore-radius', type=float, default=0.0,
                    help='ignore live 3D slab leaves within this XY radius of the robot pose (blind preset 0.40 m)')
    ap.add_argument('--nav-slab-ror-radius', type=float, default=0.20,
                    help='3-D radius-outlier filter radius for live slab leaves')
    ap.add_argument('--nav-slab-ror-min-neighbors', type=int, default=25,
                    help='minimum 3-D neighbours for live slab radius-outlier filter')
    ap.add_argument('--nav-slab-ror-passes', type=int, default=2,
                    help='iterations of live slab radius-outlier filter')
    ap.add_argument('--nav-slab-min-neighbors', type=int, default=1, help='online Nav2 3D slab minimum occupied 8-neighbours per cell')
    ap.add_argument('--nav-slab-min-component-cells', type=int, default=4, help='online Nav2 3D slab minimum 8-connected component cells')
    ap.add_argument('--nav-slab-static-consistency-m', type=float, default=0.90, help='online Nav2 3D slab static-occupancy consistency shell in metres')
    ap.add_argument('--nav-slab-static-min-component-cells', type=int, default=16, help='online Nav2 3D slab component size that may survive inside static-consistency shell')
    ap.add_argument('--nav-slab-static-fraction-threshold', type=float, default=0.75, help='online Nav2 3D slab static-shell fraction at or above which a component is dropped')
    ap.add_argument('--nav-slab-require-current', action=argparse.BooleanOptionalAction, default=True, help='online Nav2 3D slab requires current-frame occupancy for confirmed cells')
    routes.add_argument('--box-corner-revisit', action='store_true',help='opt-in three-depth cross-corner B0 revisits')
    routes.add_argument('--box-focus-revisit', action='store_true',help='raw-only middle/lower corner revisits')
    routes.add_argument('--box-two-face-revisit', action='store_true',help='raw-only two-depth stop-and-scan views')
    routes.add_argument('--box-entry-trace', action='store_true',help='raw-only B0 prefix with native estimator diagnostics')
    routes.add_argument('--box-entry-dither', action='store_true',help='B0 entry prefix with a bounded yaw-only scan')
    routes.add_argument('--box-entry-overlap', action='store_true',help='B0 same-face early overlap diagnostic prefix')
    routes.add_argument('--box-entry-overlap-x', action='store_true',help='B0 early revisit oriented to the perpendicular wall')
    routes.add_argument('--box-entry-overlap-x-lock', action='store_true',help='perpendicular-wall entry with matched observed patch aim')
    routes.add_argument('--box-entry-corner-anchor', action='store_true',help='early two-face scan from a pre-aimed B0 bench start')
    routes.add_argument('--box-entry-corner-transfer', action='store_true',help='pre-aimed B0 route with acoustic co-visibility during transfer')
    routes.add_argument('--box-entry-corner-transfer-x-hold', action='store_true',
                        help='raw-only B0 coverage check holding the X view at station B after 25s')
    routes.add_argument('--box-entry-corner-transfer-y-lock', action='store_true',help='transfer route with B aimed at the observed Y-wall patch')
    routes.add_argument('--box-entry-corner-transfer-y-mid', action='store_true',help='transfer route with B aimed midway between the two measured Y footprints')
    routes.add_argument('--box-entry-corner-transfer-y-repeat', action='store_true',
                        help='raw-only transfer route with independently repeated Y traversals')
    routes.add_argument('--box-entry-corner-transfer-y-settled', action='store_true',
                        help='raw-only transfer route with admitted heading before each Y sweep slot')
    routes.add_argument('--box-entry-corner-transfer-y-first-ready', action='store_true',
                        help='raw-only transfer route starting each sweep at the first fresh qualified heading chain')
    routes.add_argument('--box-entry-corner-transfer-y-slow', action='store_true',
                        help='raw-only first-ready transfer route, three 3s Y traversals and a 7s query wait cap')
    options = ap.parse_args()
    try:
        bringup = load_bringup(options.bringup)
        bringup.require_runnable()
    except (ValueError, FileNotFoundError, NotImplementedError) as exc:
        ap.error(str(exc))
    if options.sonar_profile is None:
        options.sonar_profile = bringup.default_sonar_profile
    entry_overlap_x_lock = options.box_entry_overlap_x_lock
    entry_overlap_x = options.box_entry_overlap_x or entry_overlap_x_lock
    entry_overlap = options.box_entry_overlap or entry_overlap_x
    entry_dither = options.box_entry_dither
    first_ready_y = options.box_entry_corner_transfer_y_first_ready or options.box_entry_corner_transfer_y_slow
    settled_y = options.box_entry_corner_transfer_y_settled or first_ready_y
    corner_transfer_enabled = (options.box_entry_corner_transfer or options.box_entry_corner_transfer_x_hold
                               or options.box_entry_corner_transfer_y_lock
                               or options.box_entry_corner_transfer_y_mid or options.box_entry_corner_transfer_y_repeat
                               or settled_y)
    corner_anchor_enabled = options.box_entry_corner_anchor or corner_transfer_enabled
    entry_trace = options.box_entry_trace or entry_dither or entry_overlap or corner_anchor_enabled
    raw_only = options.box_focus_revisit or options.box_two_face_revisit or entry_trace
    industrial_live = options.imu_profile == 'industrial' and not raw_only
    resolve_global_map_backend(options)
    unknown = options.unknown_goal
    if options.checked_launch and (unknown is None or options.moving_obstacle):
        ap.error('--checked-launch requires a static --unknown-goal run')
    if unknown is not None:
        if (raw_only or options.manual or options.blind_goal or options.nav_path
                or options.nav_base_map or options.nav_volume or options.nav_online
                or options.nav_planner_3d or options.wide_survey or options.box_corner_revisit
                or options.rtab_pose_feedback or options.echo_pose_graph_feedback):
            ap.error('--unknown-goal requires an independent odometry-frame run without prior maps or routes')
        if not all(isfinite(x) for x in unknown) or sum(x*x for x in unknown) > 8.**2:
            ap.error('--unknown-goal must be finite and inside the 8 m operating radius')
        if options.nav_seconds is not None and not 0 < options.nav_seconds < float('inf'):
            ap.error('--nav-seconds must be positive and finite')
        options.nav_replan = True
        options.fls_safety = True
    blind_goal_enabled = options.blind_goal is not None
    if blind_goal_enabled:
        if raw_only:
            ap.error('--blind-goal requires mapping mode, not a raw-only route')
        if options.nav_path is not None or options.nav_base_map is not None:
            ap.error('--blind-goal cannot be combined with --nav-path or --nav-base-map')
        if not all(isfinite(float(v)) for v in options.blind_goal):
            ap.error('--blind-goal coordinates must be finite')
    elif options.blind_round_trip:
        ap.error('--blind-round-trip requires --blind-goal')
    if blind_goal_enabled:
        options.echo_pose_graph = True
        options.echo_pose_graph_feedback = True
        options.nav_online = True
        options.nav_replan = True
        options.nav_live_3d_slab = True
        options.fls_safety = True
        if options.nav_online_period <= 0:
            options.nav_online_period = 2.0
        if options.nav_base_fallback_failures <= 0:
            options.nav_base_fallback_failures = 3
        if options.nav_slab_pose_ignore_radius <= 0:
            options.nav_slab_pose_ignore_radius = 0.40
        if options.fls_safety_trigger is None:
            options.fls_safety_trigger = 0.30
        if options.fls_safety_clear is None:
            options.fls_safety_clear = 0.42
        if options.blind_round_trip and options.echo_loop_max_yaw_diff_deg is None:
            options.echo_loop_max_yaw_diff_deg = 180.0
    if (options.echo_pose_graph_feedback or options.echo_pose_graph_rtab_links
            or options.echo_pose_graph_omni_scans):
        options.echo_pose_graph = True
    if (options.echo_pose_graph_omni_scans
            and not sonar_hardware.layout_for(options.sonar_profile).omniscan):
        ap.error('--echo-pose-graph-omni-scans requires a sonar profile with Omniscan3D side-scan sensors')
    if not 0.0 <= options.map_fusion_echo_weight <= 1.0:
        ap.error('--map-fusion-echo-weight must be in [0, 1]')
    if options.water_jerlov is not None and not 0.0 <= options.water_jerlov <= 1.0:
        ap.error('--water-jerlov must be in [0, 1]')
    for name in ('echo_loop_max_translation_correction_m', 'echo_loop_max_rotation_correction_rad',
                 'map_fusion_echo_hold_timeout_s', 'echo_rtab_node_tolerance_s'):
        value = getattr(options, name)
        if value is not None and value <= 0.0:
            ap.error(f'--{name.replace("_", "-")} must be positive')
    if raw_only and options.echo_pose_graph:
        ap.error('--echo-pose-graph requires mapping mode, not a raw-only route')
    if entry_trace and (options.full_qr_build is None or options.pace_build is None):
        ap.error('B0 entry tracing requires the original full-QR and paced simulator builds')
    if options.x_hold_replay_build is not None and not options.box_entry_corner_transfer_x_hold:
        ap.error('--x-hold-replay-build is restricted to the isolated X-hold route')
    if options.focus_wall_pace is not None and (not raw_only or options.pace_build is None
                                                or not .5 <= options.focus_wall_pace < 1.):
        ap.error('--focus-wall-pace requires a raw-only route, --pace-build and a value in [0.5, 1)')
    wall_pace = options.focus_wall_pace if options.focus_wall_pace is not None else .60
    if not 1<=options.domain<=232 or options.domain==73:
        ap.error('use an unused isolated domain')
    if Path(os.environ.get('STAGE1_BRIDGE_BUILD_ROOT','')).resolve()!=FLS_LANE:
        ap.error('source the isolated Stonefish FLS sample-clock build')
    output = options.output.resolve()
    if not output.parent.is_dir():
        ap.error('output parent must exist')
    # A stale /manual/auto or /manual/goal from a previous run must not hand
    # over or override the goal of this run.
    for name in ('auto', 'command', 'state', 'temp', 'pending', 'next.jpg', 'goal'):
        try:
            Path('/manual', name).unlink()
        except OSError:
            pass
    if blind_goal_enabled:
        blind_dir = ROOT / '.local' / f'blind-goal-{output.name}'
        try:
            options.nav_base_map, options.nav_path = write_blind_goal_assets(
                blind_dir, options.blind_goal,
                resolution=options.blind_goal_resolution_m,
                margin=options.blind_goal_margin_m,
                round_trip=options.blind_round_trip)
            if options.nav_volume is None:
                options.nav_volume = write_blind_planning_volume(
                    blind_dir, options.nav_base_map)
        except ValueError as exc:
            ap.error(str(exc))
    if getattr(options, 'nav_planner_3d', False):
        if options.nav_volume is None:
            ap.error('--nav-planner-3d requires --nav-volume')
        if not options.nav_online:
            ap.error('--nav-planner-3d requires online navigation (--blind-goal or --nav-online)')
    loader = importlib.util.spec_from_file_location('live_opti_acoustic_stage2_runner', SOURCE)
    runner = importlib.util.module_from_spec(loader)
    loader.loader.exec_module(runner)
    runner.CLOCK = FLS_LANE
    if options.echo_scan_consumer and not options.echo_shadow:
        ap.error('--echo-scan-consumer requires --echo-shadow')
    if options.native_fls_orbit and options.native_echo_sonar:
        ap.error('--native-fls-orbit cannot be combined with --native-echo-sonar')
    if options.native_fls_orbit and options.native_bin is not None:
        ap.error('--native-fls-orbit cannot be combined with --native-bin')
    if options.native_echo_sonar and options.native_bin is not None:
        ap.error('--native-echo-sonar cannot be combined with --native-bin')
    if options.native_fls_orbit:
        try:
            options.sonar_profile = profile_for_capability('native_fls_orbit')
        except ValueError as exc:
            ap.error(str(exc))
        options.sonar_factors = 'off'
        try:
            native_orbit = bringup.estimator('native_fls_orbit', required=True)
        except ValueError as exc:
            ap.error(str(exc))
        runner.NATIVE = native_orbit
        print(f'native FLS orbit: {native_orbit}', flush=True)
    elif options.native_echo_sonar:
        try:
            options.sonar_profile = profile_for_capability('svini2_sonar_factors')
        except ValueError as exc:
            ap.error(str(exc))
        options.sonar_factors = 'on'
        try:
            native_echo = bringup.estimator('svini2_sonar_factors', required=True)
        except ValueError as exc:
            ap.error(str(exc))
        runner.NATIVE = native_echo
        print(f'native Echo sonar factor: {native_echo}', flush=True)
    elif options.native_bin:
        candidate = options.native_bin.resolve()
        if not candidate.is_file():
            ap.error('native binary does not exist')
        runner.NATIVE = candidate
        print(f'native SVIn2 override: {candidate}', flush=True)
    elif options.full_qr_build is None and os.environ.get('B0_BASELINE_ESTIMATOR') != '1':
        optimized_native = bringup.estimator('svini2_optimized')
        if sonar_hardware.profile_capabilities(options.sonar_profile).get('svini2_sonar_factors'):
            # A missing release must not silently fall back to another estimator.
            sonar_native = bringup.estimator('svini2_sonar_factors', required=True)
            # Use the patched Echo-capable SVIn2 binary even with
            # --sonar-factors off: it is the only build with the high-rate
            # IMU-propagated state (needed for the 250 ms feedback age
            # contract); the sonar factors themselves are switched by the
            # snapshot YAML (isSonarUsed) and the B0_SVIN2_ECHO_SONAR env.
            runner.NATIVE = sonar_native
            print(f'native SVIn2 Echo binary: {sonar_native}', flush=True)
        elif optimized_native is not None:
            runner.NATIVE = optimized_native
            print(f'native SVIn2 optimized: {optimized_native}', flush=True)
    image_helper = image_release_helper(getattr(runner, 'NATIVE', None))
    sonar_capabilities = sonar_hardware.profile_capabilities(options.sonar_profile)
    sonar_factors_supported = bool(sonar_capabilities.get('svini2_sonar_factors'))
    sonar_echo_restored = sonar_factors_supported and options.sonar_factors in ('on', 'echo-scan')
    sonar_map_factors = sonar_factors_supported and options.sonar_factors in ('map', 'on')
    echo_scan_factors = sonar_factors_supported and options.sonar_factors == 'echo-scan'
    sonar_layout = sonar_hardware.layout_for(options.sonar_profile)
    sonar_topics = sonar_layout.recording_topics
    safety_min_peak = 18
    if not raw_only and not (RUNTIME/'opt/ros/humble/lib/rtabmap_slam/rtabmap').is_file():
        ap.error('the versioned RTAB-Map runtime is unavailable')
    paced = verified_paced_simulator(options.pace_build,FLS_LANE/'bridge-install/lib/stonefish_ros2/stonefish_simulator') if options.pace_build else None
    full_qr = native_candidate(options.full_qr_build,runner.NATIVE) if options.full_qr_build else None
    native = x_hold_replay_candidate(options.x_hold_replay_build, full_qr) if options.x_hold_replay_build else full_qr
    spawn = runner.spawn
    side_env = {'STAGE3_MULTIVIEW_SURVEY':'1','STAGE3_CONTOUR_SURVEY':'1'}
    optical_env = {} if raw_only else runtime_environment(RUNTIME)
    loop = None
    long_loop = None
    corner = None
    focus = None
    two_face = None
    voxel_m = .06
    if options.long_loop_seconds is not None:
        os.environ['STAGE3_LONG_LOOP_SECONDS'] = str(options.long_loop_seconds)
    if options.long_loop_facing is not None:
        os.environ['STAGE3_LONG_LOOP_FACING'] = options.long_loop_facing
    elif options.long_loop_outward:
        os.environ['STAGE3_LONG_LOOP_FACING'] = 'out'
    os.environ['STAGE3_LONG_LOOP_CENTER'] = 'pillar' if options.long_loop_pillar else 'box'
    os.environ['STAGE3_LIVE_WIDE_SURVEY'] = '1' if options.wide_survey else '0'
    os.environ['STAGE3_WIDE_FULL_SCAN'] = '1' if options.wide_full_scan else '0'
    os.environ['STAGE3_WIDE_DENSE'] = '1' if options.wide_dense else '0'
    os.environ['STAGE3_WIDE_EXPAND'] = '1' if options.wide_expand else '0'
    os.environ['STAGE3_WIDE_LANES'] = '1' if options.wide_lanes else '0'
    os.environ['STAGE3_WIDE_MULTIDEPTH'] = '1' if options.wide_multidepth else '0'
    os.environ['STAGE3_WIDE_MULTIANGLE'] = '1' if options.wide_multiangle else '0'
    if options.wide_speed is not None:
        os.environ['STAGE3_WIDE_SPEED'] = str(options.wide_speed)
    os.environ['STAGE3_WIDE_SECOND_BRANCH'] = '1' if options.wide_second_branch else '0'
    os.environ['STAGE3_WIDE_SEGMENTED'] = '1' if options.wide_segmented else '0'
    os.environ['STAGE3_WIDE_BLIND_CORRIDOR'] = '1' if options.wide_blind_corridor else '0'
    if options.manual_seconds is not None:
        if not options.manual_seconds > 0:
            ap.error('--manual-seconds must be positive')
        os.environ['STAGE3_MANUAL_SECONDS'] = str(options.manual_seconds)
    if options.wide_depth_sweep is not None:
        os.environ['STAGE3_WIDE_DEPTH_SWEEP'] = str(options.wide_depth_sweep)
    wide_route = None
    if options.wide_survey:
        import live_opti_acoustic_wide_survey as wide_route
    nav_route = None
    os.environ['STAGE3_LIVE_NAV_ROUTE'] = '1' if options.nav_path is not None else '0'
    os.environ['STAGE3_LIVE_NAV_WAIT_FOR_PLAN'] = '1' if blind_goal_enabled else '0'
    if options.nav_online:
        if options.nav_path is None or options.nav_base_map is None:
            ap.error('--nav-online requires --nav-path and --nav-base-map')
        options.nav_replan = True
    os.environ['STAGE3_LIVE_NAV_REPLAN'] = '1' if options.nav_replan else '0'
    os.environ['STAGE3_LIVE_NAV_PLANNER'] = 'nav2' if options.nav_online else 'astar'
    if options.nav_base_map is not None:
        os.environ['STAGE3_LIVE_NAV_BASE_MAP'] = str(options.nav_base_map.resolve())
    if options.nav_seconds is not None:
        os.environ['STAGE3_LIVE_NAV_SECONDS'] = str(options.nav_seconds)
    if unknown is not None:
        import live_unknown_goal as nav_route
    if options.nav_path is not None:
        os.environ['STAGE3_LIVE_NAV_PATH'] = str(options.nav_path.resolve())
        import live_opti_acoustic_nav_route as nav_route
    if options.box_loop:
        import live_opti_acoustic_box_loop as loop
    elif options.long_loop:
        import live_opti_acoustic_long_loop as long_loop
    elif options.box_corner_revisit:
        import live_opti_acoustic_corner_revisit as corner
    elif options.box_focus_revisit:
        import live_opti_acoustic_focus_revisit as focus
    elif options.box_two_face_revisit or entry_trace:
        import live_opti_acoustic_two_face_revisit as two_face
    route = loop or long_loop or wide_route or corner or focus or two_face or nav_route
    manual_route = None
    if options.manual:
        import live_opti_acoustic_manual as manual_route
        route = route or manual_route
    if route:
        voxel_m = .025

    def jobs(result,snapshot):
        if raw_only:
            return {'stage3_inputs':[sys.executable,str(HERE/'cloud_inputs.py'),
                                    '--scene',str(snapshot/'robot.scn'),'--odom-only']}
        opti_cmd = [sys.executable,str(HERE/'live_opti_acoustic_cloud.py'),
                    '--scene',str(snapshot/'robot.scn'),'--acoustic-voxel-m',str(voxel_m),
                    '--ros-args','-p','use_sim_time:=true',*PRIVATE_TF]
        if options.sonar_scan_topics:
            opti_cmd += ['--scan-topics']
        elif options.echo_scan_source == 'scan':
            opti_cmd += ['--echo-scan-topic', '/b0/sensors/sonar/echo/scan']
        mapping = mapping_jobs(
            result, snapshot,
            rtab_tf_topic=RTAB_TF_TOPIC if options.echo_pose_graph else LIVE_MAP_TF_TOPIC)
        # Provisional mapping odometry z must follow the pressure gauge (the
        # visual-inertial z can drift badly during deep dives, which would put
        # the map/TF at the surface while the ROV is on the seabed).
        mapping['stage3_inputs'] = [*mapping['stage3_inputs'], '--pressure-depth']
        jobs_out = {**mapping, 'opti_acoustic': opti_cmd}
        # 12-16 demo occupancy: ProbabilityMap (stereo + Echo FLS evidence rules)
        # drives both the RViz display and the replanner live obstacle overlay.
        jobs_out['probability_map'] = [
            sys.executable, str(HERE/'live_probability_map.py'),
            '--scene', str(snapshot/'robot.scn'),
            '--dump', str(result/'probability_map_full.npz'),
            *(['--unknown-goal', *map(str, unknown)] if unknown is not None else []),
            '--ros-args', '-p', 'use_sim_time:=true', *PRIVATE_TF]
        if options.rtab_stereo_median_kernel > 1:
            jobs_out['stage3_inputs'] += ['--stereo-median-kernel',
                                          str(options.rtab_stereo_median_kernel)]
        if options.echo_shadow:
            jobs_out['echo_shadow'] = [
                sys.executable, str(ROOT/'src/b0/adapters/sim_stonefish/echo_node.py'),
                '--trace', str(result/'echo_shadow.jsonl'),
                '--summary', str(result/'echo_shadow_summary.json')]
            if options.echo_scan_consumer:
                jobs_out['echo_scan_consumer'] = [
                    sys.executable, str(ROOT/'src/b0/adapters/ros2/echo_scan_consumer.py'),
                    '--topic', '/b0/sensors/sonar/echo/scan',
                    '--trace', str(result/'echo_scan_consumer.jsonl'),
                    '--summary', str(result/'echo_scan_consumer_summary.json')]
        elif (options.sonar_scan_topics or options.echo_scan_source == 'scan'
              or options.echo_sonar_source == 'scan' or options.echo_pose_graph):
            jobs_out['echo_scan_publisher'] = [
                sys.executable, str(ROOT/'src/b0/adapters/sim_stonefish/echo_node.py'),
                '--summary', str(result/'echo_scan_publisher_summary.json')]
        if options.echo_pose_graph:
            extra_omni_args = []
            if options.echo_pose_graph_omni_scans:
                jobs_out['omni_scan_publisher'] = [
                    sys.executable, str(ROOT/'src/b0/adapters/sim_stonefish/omni_node.py'),
                    '--summary', str(result/'omni_scan_publisher_summary.json')]
                extra_omni_args = [
                    '--extra-scan-topic', '/b0/sensors/sonar/omniscan3d_port/scan',
                    '--extra-scan-topic', '/b0/sensors/sonar/omniscan3d_stbd/scan']
            echo_loop_args = []
            if options.echo_loop_yaw is not None:
                echo_loop_args.append('--use-loop-yaw' if options.echo_loop_yaw else '--no-use-loop-yaw')
            if options.echo_loop_max_translation_correction_m is not None:
                echo_loop_args += ['--loop-max-translation-correction-m',
                                   str(options.echo_loop_max_translation_correction_m)]
            if options.echo_loop_max_rotation_correction_rad is not None:
                echo_loop_args += ['--loop-max-rotation-correction-rad',
                                   str(options.echo_loop_max_rotation_correction_rad)]
            if options.echo_rtab_node_tolerance_s is not None:
                echo_loop_args += ['--rtab-node-time-tolerance-s',
                                   str(options.echo_rtab_node_tolerance_s)]
            if options.echo_rtab_link_min_interval_s is not None:
                echo_loop_args += ['--rtab-link-min-interval-s',
                                   str(options.echo_rtab_link_min_interval_s)]
            if options.echo_min_intensity is not None:
                echo_loop_args += ['--min-intensity', str(options.echo_min_intensity)]
            if options.echo_loop_max_yaw_diff_deg is not None:
                echo_loop_args += ['--loop-max-yaw-diff-deg',
                                   str(options.echo_loop_max_yaw_diff_deg)]
            if options.echo_loop_max_candidates is not None:
                echo_loop_args += ['--loop-max-candidates',
                                   str(options.echo_loop_max_candidates)]
            jobs_out['echo_pose_graph'] = [
                sys.executable, str(ROOT/'src/b0/adapters/ros2/echo_pose_graph_node.py'),
                '--scan-topic', '/b0/sensors/sonar/echo/scan',
                '--odom-topic', '/stage3/provisional/odometry',
                '--tf-topic', ECHO_POSE_GRAPH_TF_TOPIC,
                '--trace', str(result/'echo_pose_graph.jsonl'),
                '--summary', str(result/'echo_pose_graph_summary.json'),
                '--keyframes-out', str(result/'echo_keyframes.npz'),
                *(['--relocalization'] if options.echo_relocalization else []),
                *extra_omni_args, *echo_loop_args,
                *(['--rtab-add-link'] if options.echo_pose_graph_rtab_links else [])]
            jobs_out['unified_map_tf'] = [
                sys.executable, str(ROOT/'src/b0/adapters/ros2/unified_map_tf_node.py'),
                '--rtab-tf-topic', RTAB_TF_TOPIC,
                '--echo-tf-topic', ECHO_POSE_GRAPH_TF_TOPIC,
                '--out-tf-topic', LIVE_MAP_TF_TOPIC,
                '--echo-weight', str(options.map_fusion_echo_weight),
                *(['--trusted-echo-relocalization'] if options.echo_relocalization else []),
                *(['--max-echo-update-age-s', str(options.map_fusion_echo_hold_timeout_s)]
                  if options.map_fusion_echo_hold_timeout_s is not None else []),
                '--trace', str(result/'unified_map_tf.jsonl'),
                '--summary', str(result/'unified_map_tf_summary.json')]
        if (options.sonar_scan_topics and sonar_layout.omniscan
                and not options.echo_pose_graph_omni_scans):
            jobs_out['omni_scan_publisher'] = [
                sys.executable, str(ROOT/'src/b0/adapters/sim_stonefish/omni_node.py'),
                '--summary', str(result/'omni_scan_publisher_summary.json')]
        if options.nav_online:
            jobs_out.update({
                'nav2_planner': ['ros2','run','nav2_planner','planner_server','--ros-args',
                                 '--params-file',str(snapshot/'nav2.yaml'),*PRIVATE_TF],
                'nav2_lifecycle': ['ros2','run','nav2_lifecycle_manager','lifecycle_manager',
                                   '--ros-args','-r','__node:=stage3_nav2_lifecycle',
                                   '-p','autostart:=true','-p','node_names:=[planner_server]'],
                'nav2_replanner': [sys.executable,str(HERE/'live_nav2_replanner.py'),
                                   '--base-map',str(options.nav_base_map.resolve()),
                                   '--initial-path',str(options.nav_path.resolve()),
                                   '--output',str(result/'nav2_replan.jsonl'),
                                   '--clearance',str(options.nav_replanner_clearance),
                                   '--replan-period',str(options.nav_online_period),
                                   *(['--corridor-radius', '8.0'] if blind_goal_enabled else []),
                                   '--base-fallback-after-failures',str(options.nav_base_fallback_failures),
                                   *(['--no-live-overlay'] if options.nav_no_live_overlay else []),
                                   *(['--live-3d-slab'] if options.nav_live_3d_slab else []),
                                   *(['--volume', str(options.nav_volume.resolve())] if options.nav_volume is not None else []),
                                   *(['--planner-3d', '--planner-3d-period', str(options.nav_planner_3d_period)]
                                     if getattr(options, 'nav_planner_3d', False) else []),
                                   '--static-filter-voxels', str(options.nav_static_filter_voxels),
                                   '--slab-confirm-frames', str(options.nav_slab_confirm_frames),
                                   '--slab-window-frames', str(options.nav_slab_window_frames),
                                   '--slab-min-cell-leaves', str(options.nav_slab_min_cell_leaves),
                                   '--slab-pose-ignore-radius', str(options.nav_slab_pose_ignore_radius),
                                   '--slab-ror-radius', str(options.nav_slab_ror_radius),
                                   '--slab-ror-min-neighbors', str(options.nav_slab_ror_min_neighbors),
                                   '--slab-ror-passes', str(options.nav_slab_ror_passes),
                                   '--slab-min-neighbors', str(options.nav_slab_min_neighbors),
                                   '--slab-min-component-cells', str(options.nav_slab_min_component_cells),
                                   '--slab-static-consistency-m', str(options.nav_slab_static_consistency_m),
                                   '--slab-static-min-component-cells', str(options.nav_slab_static_min_component_cells),
                                   '--slab-static-fraction-threshold', str(options.nav_slab_static_fraction_threshold),
                                   *(['--slab-require-current'] if options.nav_slab_require_current else ['--no-slab-require-current'])]})
        if options.manual:
            jobs_out['manual_bridge'] = [sys.executable, str(HERE/'manual_live_bridge.py'), str(result)]
            jobs_out['manual_view'] = [sys.executable, '-c',
                                       'import sys; sys.path.insert(0, "stage3"); import manual_sim; manual_sim.camera()']
        return jobs_out

    def snapshot(directory):
        profile_data = sonar_hardware.load_profile(options.sonar_profile)
        rate_hz = (options.fls_rate if options.fls_rate is not None
                   else (20 if options.native_fls_orbit else None))
        if not profile_data['allow_any_rate']:
            rate_hz = None
        sonar_hardware.install(directory/'robot.scn', options.sonar_profile, rate_hz=rate_hz)
        prepare(directory,[*runner.TOPICS,*extra_topics],profile=options.sonar_profile,
                live_orbit=options.native_fls_orbit)
        apply_water_jerlov(directory, options.water_jerlov)
        if options.no_water_particles:
            disable_water_particles(directory)
        # IMU-propagated state is what keeps the feedback age far below
        # the 250 ms contract; it must not depend on the in-estimator sonar
        # factors (--sonar-factors off used to disable it as a side effect).
        if options.svin2_imu_propagated_state and sonar_factors_supported:
            enable_imu_propagated_state(directory)
        if options.native_fls_orbit:
            app = directory/'svin2-application.yaml'
            text = app.read_text()
            if text.count('  maxIterations: 10\n') != 1:
                raise ValueError('unexpected solver maxIterations before native FLS orbit')
            app.write_text(text.replace('  maxIterations: 10\n', '  maxIterations: 8\n'))
        if sonar_echo_restored:
            app = directory/'svin2-application.yaml'
            text = app.read_text()
            if text.count('\nisSonarUsed: false\n') != 1:
                raise ValueError('unexpected isSonarUsed before native Echo sonar')
            text = text.replace('\nisSonarUsed: false\n', '\nisSonarUsed: true\n')
            text += '''sonar_params:
    T_SSo:
        [1.0, 0.0, 0.0, 0.24,
         0.0, 1.0, 0.0, 0.0,
         0.0, 0.0, 1.0, -0.04,
         0.0, 0.0, 0.0, 1.0]
    association_half_azimuth_rad: 0.017453292519943295
    association_half_elevation_rad: 0.05
    association_range_gate_m: 0.11573146292585171
'''
            app.write_text(text)
        if industrial_live:
            configure_live_sensors(directory, enhanced=image_helper is not None)
        if options.crate_texture_control:
            from loop_survey_reference import add_crate_texture
            add_crate_texture(directory/'world.scn', directory)
        if options.moving_obstacle:
            if options.moving_crossing is not None:
                os.environ['B0_MOVING_CROSSING'] = options.moving_crossing
            from run_b0_dynamic_trial import change_trajectory
            change_trajectory(directory/'world.scn')
            cond = yaml.safe_load((directory/'condition.yaml').read_text())
            cond.setdefault('features', {})['moving_obstacle'] = True
            (directory/'condition.yaml').write_text(yaml.safe_dump(cond, sort_keys=False, allow_unicode=True))
        if not raw_only:
            config = map_config_for('linear-half-2hz-latest')
            params = {'Grid/CellSize':'0.06', 'Grid/RangeMax':'4.0',
                      'Grid/RayTracing':'true' if options.octomap_raytracing else 'false',
                      'Grid/NoiseFilterRadius':'0.15', 'Grid/NoiseFilterMinNeighbors':'6'}
            if options.rtabmap_memory_thr > 0:
                params['Rtabmap/MemoryThr'] = str(options.rtabmap_memory_thr)
            if options.rtabmap_time_thr > 0:
                params['Rtabmap/TimeThr'] = str(options.rtabmap_time_thr)
            if options.rtabmap_linear_update is not None:
                params['RGBD/LinearUpdate'] = str(options.rtabmap_linear_update)
            if options.rtabmap_detection_rate is not None:
                params['Rtabmap/DetectionRate'] = str(options.rtabmap_detection_rate)
            if options.rtabmap_max_nodes is not None:
                params['GridGlobal/MaxNodes'] = str(options.rtabmap_max_nodes)
            if options.rtabmap_update_error is not None:
                params['GridGlobal/UpdateError'] = str(options.rtabmap_update_error)
            if options.rtabmap_map_always_update is not None:
                params['map_always_update'] = bool(options.rtabmap_map_always_update)
            if options.loop_optimize_max_error is not None:
                params['RGBD/OptimizeMaxError'] = str(options.loop_optimize_max_error)
            config['/**']['ros__parameters'].update(params)
            (directory/'rtabmap.yaml').write_text(yaml.safe_dump(config))
            if options.nav_online:
                nav2_cfg = {
                    'planner_server': {'ros__parameters': {
                        'use_sim_time': True, 'planner_plugins': ['GridBased'],
                        'GridBased': {'plugin': 'nav2_smac_planner/SmacPlanner2D', 'tolerance': 0.0,
                                      'allow_unknown': False, 'downsample_costmap': False,
                                      'smoother': {'max_iterations': 0}}}},
                    'global_costmap': {'global_costmap': {'ros__parameters': {
                        'use_sim_time': True, 'global_frame': 'stage3_map',
                        'robot_base_frame': 'stage3_base_link', 'transform_tolerance': 0.5,
                        'rolling_window': False, 'resolution': 0.06, 'robot_radius': options.nav_robot_radius,
                        'track_unknown_space': True, 'update_frequency': 5.0, 'publish_frequency': 5.0,
                        'plugins': ['static_layer', 'inflation'],
                        'static_layer': {'plugin': 'nav2_costmap_2d::StaticLayer',
                                         'map_topic': '/stage3/nav/live_map',
                                         'map_subscribe_transient_local': True,
                                         'subscribe_to_updates': False, 'footprint_clearing_enabled': False},
                        'inflation': {'plugin': 'nav2_costmap_2d::InflationLayer',
                                      'inflation_radius': options.nav_inflation_radius, 'cost_scaling_factor': 3.0,
                                      'inflate_unknown': False}}}}}
                (directory/'nav2.yaml').write_text(yaml.safe_dump(nav2_cfg))
                shutil.copy2(HERE/'live_nav2_replanner.py', directory/'live_nav2_replanner.py')
            (output/'stage3_observer').mkdir()
        (directory/'live_jobs.json').write_text(json.dumps(jobs(output,directory),indent=2)+'\n')
        route_name = ('live manual driving' if manual_route is not None else 'B0 two-face survey entry prefix with native traces' if entry_trace else 'middle/lower stops at two distinct faces' if two_face else 'middle/lower short two-view revisits' if focus else 'three-depth box corner revisits' if corner else 'wide-area multi-target survey loop' if wide_route else '30-minute continuous box orbit' if long_loop else 'Nav2 path tracking' if nav_route else 'two-depth closed box loops'
                      if loop else 'existing box-facing multiview')
        mount_note = ('forward downward vertical fan diagnostic' if not sonar_layout.omniscan else
                      'Echo forward 120x20 deg 256-beam horizontal fan + Omniscan3D dual 90 deg side-scan fans, '
                      'underbody-centre (x=0,y=0,z=0.22 FRD), 45 deg forward-outward yaw, 12 deg down tilt')
        if blind_goal_enabled:
            shutil.copy2(options.nav_path, directory/'blind_goal_initial_path.json')
            shutil.copy2(options.nav_base_map, directory/'blind_goal_base_map.npz')
            if options.nav_volume is not None and Path(options.nav_volume).is_file():
                shutil.copy2(options.nav_volume, directory/'blind_goal_planning_volume.npz')
        mode = dict(route=route_name, global_map_backend=options.global_map_backend,
                    bringup=bringup.name, bringup_mode=bringup.mode,
                    water_jerlov=options.water_jerlov,
                    blind_goal=list(map(float, options.blind_goal)) if blind_goal_enabled else None,
                    blind_round_trip=bool(options.blind_round_trip),
                    blind_goal_margin_m=options.blind_goal_margin_m,
                    blind_goal_resolution_m=options.blind_goal_resolution_m,
                    imu_profile=options.imu_profile,
                    sonar_factors=('echo-scan' if echo_scan_factors else
                                   'echo' if sonar_echo_restored else
                                   'map' if sonar_map_factors else 'off'),
                    echo_scan_sigma=options.echo_scan_sigma if echo_scan_factors else None,
                    echo_scan_voxel=options.echo_scan_voxel if echo_scan_factors else None,
                    echo_scan_max_age=options.echo_scan_max_age if echo_scan_factors else None,
                    covariance_calibration=options.covariance_calibration,
                    native_fls_orbit=options.native_fls_orbit, native_echo_sonar=sonar_echo_restored,
                    native_svin2_binary=str(runner.NATIVE) if getattr(runner, 'NATIVE', None) else None,
                    isolated_recovery_deadline_s=route.RECOVERY_DEADLINE_S if route else RECOVERY_DEADLINE_S,
                    individual_loss_timeout_s=2, acoustic_voxel_m=voxel_m, truth_odom_for_postrun_scoring=bool(route),
                    sonar_profile=options.sonar_profile, sonar_layout=sonar_layout.as_dict(),
                    echo_shadow=bool(options.echo_shadow),
                    echo_scan_source=options.echo_scan_source,
                    echo_sonar_source=options.echo_sonar_source,
                    sonar_scan_topics=bool(options.sonar_scan_topics),
                    echo_scan_consumer=bool(options.echo_scan_consumer),
                    echo_pose_graph=bool(options.echo_pose_graph),
                    echo_pose_graph_feedback=bool(options.echo_pose_graph_feedback),
                    echo_pose_graph_rtab_links=bool(options.echo_pose_graph_rtab_links),
                    echo_pose_graph_omni_scans=bool(options.echo_pose_graph_omni_scans),
                    echo_loop_yaw=options.echo_loop_yaw,
                    echo_loop_max_translation_correction_m=options.echo_loop_max_translation_correction_m,
                    echo_loop_max_rotation_correction_rad=options.echo_loop_max_rotation_correction_rad,
                    map_fusion_echo_hold_timeout_s=options.map_fusion_echo_hold_timeout_s,
                    echo_rtab_node_tolerance_s=options.echo_rtab_node_tolerance_s,
                    echo_rtab_link_min_interval_s=options.echo_rtab_link_min_interval_s,
                    map_frame_unification=bool(options.echo_pose_graph),
                    map_fusion_echo_weight=(options.map_fusion_echo_weight
                                            if options.echo_pose_graph else None),
                    simulated_fls_mount=mount_note)
        if loop:
            mode.update(upper_lap_s=[loop.UPPER_START_S,loop.UPPER_END_S],lower_lap_s=[loop.LOWER_START_S,loop.LOWER_END_S],
                        task_seconds=loop.TASK_SECONDS)
        if long_loop:
            mode.update(task_seconds=long_loop.TASK_SECONDS, continuous_orbit=True)
        if wide_route is not None:
            mode.update(task_seconds=wide_route.TASK_SECONDS, wide_survey=True, waypoints=wide_route.WAYPOINTS_LOCAL)
        if corner:
            mode.update(revisit_passes_s=corner.PASSES,task_seconds=corner.TASK_SECONDS)
            shutil.copy2(HERE/'live_opti_acoustic_corner_revisit.py',directory/'live_opti_acoustic_corner_revisit.py')
        if raw_only:
            mode.pop('acoustic_voxel_m')
            mode.update(raw_only=True, wall_pace_requested=wall_pace if paced else None,
                        revisit_passes_s=route.PASSES,task_seconds=route.TASK_SECONDS,
                        sweep_angles_deg=[route.NEAR_DEG,route.FAR_DEG])
            if focus:
                mode['focus_corner_windows_s']=focus.CORNER_WINDOWS_S
            for name in (route.__name__+'.py','cloud_inputs.py','local_mapping_odom.py'):
                shutil.copy2(HERE/name,directory/name)
        if entry_trace:
            mode.update(entry_trace=True,task_seconds=two_face.PASSES['middle_forward'][0],source_route_task_seconds=two_face.TASK_SECONDS,
                        revisit_passes_s={}, capture_scope='same B0 route until first wall dwell; native diagnostics only')
            if entry_dither:
                import live_opti_acoustic_entry_dither as dither
                mode.update(entry_dither=dict(yaw_amplitude_deg=dither.DITHER_AMPLITUDE_DEG,yaw_period_s=dither.DITHER_PERIOD_S,
                                              support_active_s=[dither.DITHER_START_S,dither.DITHER_END_S]),
                            capture_scope='same B0 XYZ reference until first wall dwell; yaw-only diagnostic sweep')
                shutil.copy2(HERE/'live_opti_acoustic_entry_dither.py',directory/'live_opti_acoustic_entry_dither.py')
            if corner_anchor_enabled:
                if corner_transfer_enabled:
                    import live_opti_acoustic_entry_corner_transfer as corner_anchor
                else:
                    import live_opti_acoustic_entry_corner_anchor as corner_anchor
                corner_anchor.install_seed_heading(directory/'world.scn')
                mode.update(entry_corner_anchor=True, early_overlap_passes_s=corner_anchor.PASSES,
                            bench_seed_heading_rad=corner_anchor.SEED_YAW,
                            capture_scope='pre-aimed B0 bench start, two independent wall directions')
                for name in ('live_opti_acoustic_entry_corner_anchor.py','live_opti_acoustic_entry_overlap.py'):
                    shutil.copy2(HERE/name,directory/name)
                if corner_transfer_enabled:
                    mode.update(entry_corner_transfer=True, transfer_active_s=corner_anchor.PASSES['x_transfer'],
                                capture_scope='pre-aimed B0 bench start, X observed throughout transfer')
                    if options.box_entry_corner_transfer_x_hold:
                        mode.update(x_hold_scan_edges_s=corner_anchor.X_HOLD_SCAN_S,
                                    early_overlap_passes_s={k: v for k,v in corner_anchor.PASSES.items() if k!='y_query'},
                                    task_seconds=corner_anchor.TASK_SECONDS,
                                    capture_scope='original B0 prefix through 25 s; stationary X co-visibility screen, no return leg')
                    if options.box_entry_corner_transfer_y_lock:
                        mode['y_query_patch_override']=corner_anchor.LOCKED_Y_PATCH
                    elif options.box_entry_corner_transfer_y_mid or options.box_entry_corner_transfer_y_repeat or settled_y:
                        mode['y_query_patch_override']=corner_anchor.MID_Y_PATCH
                    if options.box_entry_corner_transfer_y_repeat or settled_y:
                        mode['y_repeat_sweeps'] = dict(count=corner_anchor.Y_SWEEPS,
                                                       amplitude_deg=corner_anchor.Y_SWEEP_DEG,
                                                       waveform='alternating_cosine')
                        mode['capture_scope'] += '; both Y slots use three independent traversals'
                    if settled_y:
                        mode.update(y_settle=corner_anchor.SETTLE_SPEC,task_seconds=corner_anchor.SETTLED_TASK_SECONDS,
                                    early_overlap_passes_s=corner_anchor.SETTLED_PASSES,
                                    transfer_active_s=corner_anchor.SETTLED_PASSES['x_transfer'])
                        mode['capture_scope'] += '; each Y slot requires admitted heading before scanning'
                    if first_ready_y:
                        mode['y_first_ready']=(corner_anchor.SLOW_Y_SPEC if options.box_entry_corner_transfer_y_slow
                                               else corner_anchor.FIRST_READY_SPEC)
                        mode['y_first_ready_resume_source_fence']=True
                        mode['capture_scope'] += '; actual sweep starts follow first received evidence'
                    if options.box_entry_corner_transfer_y_slow:
                        mode.update(y_settle=corner_anchor.SLOW_SETTLE_SPEC, task_seconds=corner_anchor.SLOW_Y_TASK_SECONDS,
                                    early_overlap_passes_s=corner_anchor.SLOW_Y_PASSES,
                                    transfer_active_s=corner_anchor.SLOW_Y_PASSES['x_transfer'])
                        mode['capture_scope'] += '; slow Y 9s acquisitions and a 7s query settle cap'
                    shutil.copy2(HERE/'live_opti_acoustic_entry_corner_transfer.py',directory/'live_opti_acoustic_entry_corner_transfer.py')
            if entry_overlap:
                import live_opti_acoustic_entry_overlap as overlap
                mode.update(entry_overlap=True, early_overlap_passes_s=overlap.PASSES,
                            capture_scope='same known wall intentionally observed twice before 31s; B0 diagnostic route')
                shutil.copy2(HERE/'live_opti_acoustic_entry_overlap.py',directory/'live_opti_acoustic_entry_overlap.py')
                if entry_overlap_x:
                    mode['entry_overlap_x']=True
                    shutil.copy2(HERE/'live_opti_acoustic_entry_overlap_x.py',directory/'live_opti_acoustic_entry_overlap_x.py')
                    if entry_overlap_x_lock:
                        import live_opti_acoustic_entry_overlap_x_locked as overlap_locked
                        mode['entry_overlap_x_lock']=dict(tangential_target_by_view=overlap_locked.TARGET_BY_VIEW)
                        shutil.copy2(HERE/'live_opti_acoustic_entry_overlap_x_locked.py',directory/'live_opti_acoustic_entry_overlap_x_locked.py')
        elif two_face:
            mode.update(face_by_pass=two_face.FACE_BY_PASS, yaw_dither_deg=two_face.YAW_DITHER_DEG,
                        capture_scope='stationary survey positions and prescribed local sonar sweep; no simulated visual blackout')
        if route:
            shutil.copy2(HERE/'live_opti_acoustic_box_loop.py',directory/'live_opti_acoustic_box_loop.py')
        if long_loop:
            shutil.copy2(HERE/'live_opti_acoustic_long_loop.py',directory/'live_opti_acoustic_long_loop.py')
        if wide_route is not None:
            shutil.copy2(HERE/'live_opti_acoustic_wide_survey.py',directory/'live_opti_acoustic_wide_survey.py')
        if unknown is not None:
            mode.update(route='unknown goal', unknown_goal_odom=unknown, task_seconds=route.TASK_SECONDS)
            if options.checked_launch:
                from sim_checked_launch import check_launch
                mode['checked_launch'] = check_launch(directory/'world.scn')
                shutil.copy2(HERE/'sim_checked_launch.py', directory/'sim_checked_launch.py')
            for file in (HERE/'live_unknown_goal.py', HERE/'live_probability_map.py',
                         ROOT/'src/b0/navigation/unknown_goal.py'):
                shutil.copy2(file, directory/file.name)
        elif nav_route is not None:
            shutil.copy2(HERE/'live_opti_acoustic_nav_route.py',directory/'live_opti_acoustic_nav_route.py')
        if manual_route is not None:
            shutil.copy2(HERE/'live_opti_acoustic_manual.py',directory/'live_opti_acoustic_manual.py')
        if options.fls_safety:
            shutil.copy2(HERE/'live_opti_acoustic_safety.py',directory/'live_opti_acoustic_safety.py')
        if options.rtab_pose_feedback or options.echo_pose_graph_feedback:
            shutil.copy2(HERE/'live_opti_acoustic_map_feedback.py',directory/'live_opti_acoustic_map_feedback.py')
        (directory/'live_route.json').write_text(json.dumps(mode,indent=2)+'\n')
        for name in ('run_b0_live_opti_acoustic.py','live_opti_acoustic_cloud.py','sonar_hardware.py',
                     'live_opti_acoustic_survey_reference.py',
                     'contour_multiview_reference.py','contour_survey_reference.py'):
            shutil.copy2(HERE/name, directory/name)
        if options.pace_build:
            shutil.copy2(options.pace_build,directory/'paced-simulator-build.json')
        if options.full_qr_build:
            shutil.copy2(options.full_qr_build,directory/'native-build.json')
        if options.x_hold_replay_build:
            shutil.copy2(options.x_hold_replay_build,directory/'x-hold-replay-build.json')
            (directory/'x-hold-replay-settings.json').write_text(json.dumps(X_HOLD_REPLAY_SETTINGS,indent=2)+'\n')

    cpu_groups = {'pilot':'0,1', 'router':'0,1', 'svin2':'2-11', 'rtabmap':'14-19', 'bag':'12,13', 'stonefish':'12,13', 'graph':'12,13', 'opti_acoustic':'12,13', 'probability_map':'18,19', 'echo_pose_graph':'16,17', 'unified_map_tf':'12,13', 'stage3_inputs':'12,13', 'stage3_observer':'12,13', 'allocator':'12,13', 'clock':'12,13', 'nav2_planner':'12,13', 'nav2_lifecycle':'12,13', 'nav2_replanner':'12,13'}

    if image_helper is not None:
        cpu_groups.update(bag='14-17', stonefish='12-19', opti_acoustic='14-19', stage3_inputs='14-19')
    elif os.environ.get('B0_FLS_BINS') == '1':
        cpu_groups['stonefish'] = '12-19'

    def pin_cpus(label, argv):
        if not options.cpu_isolate:
            return argv
        cpus = cpu_groups.get(label)
        if not cpus or not shutil.which('taskset'):
            return argv
        return ['taskset', '-c', cpus, *argv]

    def launch(log,processes,label,argv,env=None):
        env=dict(env or {})
        if label=='rtabmap':
            env.setdefault('OMP_NUM_THREADS', str(options.rtabmap_omp_threads))
            env.setdefault('OPENBLAS_NUM_THREADS', '1')
        if label=='svin2':
            argv=native_command(argv,output/'config_snapshot')
        if label=='bag':
            if os.environ.get('B0_MIN_RECORD') == '1':
                # Diagnostic runs that only need the live map dump: skip the
                # multi-GB raw camera/sonar image topics in the bag recording.
                heavy = ('/bluerov2/stereo/', '/bluerov2/optical_acoustic_fls/',
                         '/bluerov2/omniscan3d/', '/stage3/opti_acoustic/cloud_map')
                argv = [a for a in argv if not a.startswith(heavy)]
            else:
                validate_topics(argv[argv.index('-o')+2:], profile=options.sonar_profile)
            if image_helper is not None and os.environ.get('B0_MIN_RECORD') == '1':
                # Only the evidence recorder gets additional buffering. No change
                # to publisher, estimator, mapping or control subscription QoS.
                topics = ('/bluerov2/imu', '/bluerov2/odometry', '/tf', '/stage3/live_tf',
                          '/stage3/provisional/odometry', '/stage2/feedback/odometry',
                          '/stage2_vio/okvis_odometry', '/stage2_vio/stage2_state_quality')
                profile = output / 'config_snapshot' / 'recorder_qos.yaml'
                profile.write_text(''.join(
                    f'{t}:\n  history: keep_last\n  depth: 256\n  reliability: reliable\n  durability: volatile\n'
                    for t in topics if t in argv))
                i = argv.index('-o')
                argv = argv[:i] + ['--qos-profile-overrides-path', str(profile)] + argv[i:]
            env={**optical_env,**env}
        if label=='pilot':
            env.update(side_env)
            env['STAGE3_SONAR_PROFILE']=options.sonar_profile
            env['STAGE3_FLS_BEAMS']=str(sonar_layout.fls.beams)
            env['STAGE3_FLS_BINS']=str(sonar_layout.fls.bins)
            env['STAGE3_FLS_MIN_RANGE']=str(sonar_layout.fls.range_min)
            env['STAGE3_FLS_MAX_RANGE']=str(sonar_layout.fls.range_max)
            env['STAGE3_FLS_MIN_PEAK']=str(safety_min_peak)
            env['STAGE3_LIVE_BOX_LOOP']='1' if loop else '0'
            env['STAGE3_LIVE_LONG_LOOP']='1' if long_loop else '0'
            env['STAGE3_LIVE_WIDE_SURVEY']='1' if wide_route is not None else '0'
            env['STAGE3_WIDE_FULL_SCAN']='1' if options.wide_full_scan else '0'
            env['STAGE3_WIDE_SECOND_BRANCH']='1' if options.wide_second_branch else '0'
            env['STAGE3_WIDE_DENSE']='1' if options.wide_dense else '0'
            env['STAGE3_WIDE_EXPAND']='1' if options.wide_expand else '0'
            env['STAGE3_WIDE_LANES']='1' if options.wide_lanes else '0'
            env['STAGE3_WIDE_MULTIDEPTH']='1' if options.wide_multidepth else '0'
            env['STAGE3_WIDE_MULTIANGLE']='1' if options.wide_multiangle else '0'
            if options.wide_speed is not None:
                env['STAGE3_WIDE_SPEED']=str(options.wide_speed)
            env['STAGE3_WIDE_SEGMENTED']='1' if options.wide_segmented else '0'
            env['STAGE3_WIDE_BLIND_CORRIDOR']='1' if options.wide_blind_corridor else '0'
            if options.wide_depth_sweep is not None:
                env['STAGE3_WIDE_DEPTH_SWEEP']=str(options.wide_depth_sweep)
            env['STAGE3_LIVE_NAV_ROUTE']='1' if nav_route is not None else '0'
            env['STAGE3_UNKNOWN_GOAL']=' '.join(map(str, unknown)) if unknown is not None else ''
            env['STAGE3_LIVE_MANUAL']='1' if options.manual else '0'
            if options.manual_seconds is not None:
                env['STAGE3_MANUAL_SECONDS']=str(options.manual_seconds)
            env['STAGE3_LIVE_NAV_WAIT_FOR_PLAN']='1' if blind_goal_enabled else '0'
            if options.nav_path is not None:
                env['STAGE3_LIVE_NAV_PATH']=str(options.nav_path.resolve())
            env['STAGE3_LIVE_NAV_REPLAN']='1' if options.nav_replan else '0'
            env['STAGE3_LIVE_NAV_PLANNER']='nav2' if options.nav_online else 'astar'
            if options.nav_base_map is not None:
                env['STAGE3_LIVE_NAV_BASE_MAP']=str(options.nav_base_map.resolve())
            if options.nav_seconds is not None:
                env['STAGE3_LIVE_NAV_SECONDS']=str(options.nav_seconds)
            env['STAGE3_LONG_LOOP_CENTER']='pillar' if options.long_loop_pillar else 'box'
            env['STAGE3_LONG_LOOP_FACING']=os.environ.get('STAGE3_LONG_LOOP_FACING','in')
            env['STAGE3_LIVE_FLS_SAFETY']='1' if options.fls_safety else '0'
            if options.fls_safety_trigger is not None:
                env['STAGE3_FLS_SAFETY_TRIGGER_M']=str(options.fls_safety_trigger)
            if options.fls_safety_clear is not None:
                env['STAGE3_FLS_SAFETY_CLEAR_M']=str(options.fls_safety_clear)
            env['STAGE3_LIVE_MAP_FEEDBACK']='1' if (options.rtab_pose_feedback or options.echo_pose_graph_feedback) else '0'
            if options.echo_pose_graph_feedback:
                env['STAGE3_MAP_FEEDBACK_TRACE']=str(output/'map_feedback.jsonl')
            env['STAGE3_LIVE_BOX_CORNER_REVISIT']='1' if corner else '0'
            env['STAGE3_LIVE_BOX_FOCUS_REVISIT']='1' if focus else '0'
            env['STAGE3_LIVE_BOX_TWO_FACE_REVISIT']='1' if two_face else '0'
            env['STAGE3_LIVE_ENTRY_TRACE']='1' if entry_trace else '0'
            env['STAGE3_LIVE_ENTRY_DITHER']='1' if entry_dither else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_ANCHOR']='1' if corner_anchor_enabled else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER']='1' if corner_transfer_enabled else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_X_HOLD']='1' if options.box_entry_corner_transfer_x_hold else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_LOCK']='1' if options.box_entry_corner_transfer_y_lock else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_MID']='1' if options.box_entry_corner_transfer_y_mid else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_REPEAT']='1' if options.box_entry_corner_transfer_y_repeat else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_SETTLED']='1' if options.box_entry_corner_transfer_y_settled else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_FIRST_READY']='1' if options.box_entry_corner_transfer_y_first_ready else '0'
            env['STAGE3_LIVE_ENTRY_CORNER_TRANSFER_Y_SLOW']='1' if options.box_entry_corner_transfer_y_slow else '0'
            env['STAGE3_LIVE_ENTRY_OVERLAP']='1' if entry_overlap else '0'
            env['STAGE3_LIVE_ENTRY_OVERLAP_X']='1' if entry_overlap_x else '0'
            env['STAGE3_LIVE_ENTRY_OVERLAP_X_LOCK']='1' if entry_overlap_x_lock else '0'
            env['STAGE3_LIVE_FROZEN_PILOT']=str(output/'config_snapshot/pilot.py')
        if label=='svin2':
            env['B0_ZUPT']=os.environ.get('B0_ZUPT','1')
            env['B0_NATIVE_SONAR']='1' if (sonar_map_factors or echo_scan_factors) else '0'
            if echo_scan_factors:
                env['B0_NATIVE_SONAR_MASK']='1'
                env['B0_NATIVE_SONAR_SIGMA']=str(options.echo_scan_sigma)
                env['B0_NATIVE_SONAR_VOXEL']=str(options.echo_scan_voxel)
                env['B0_NATIVE_SONAR_MAX_AGE']=str(options.echo_scan_max_age)
            if sonar_echo_restored:
                env['B0_SVIN2_ECHO_SONAR']='1'
            if options.echo_sonar_source == 'scan':
                env['B0_SVIN2_ECHO_SCAN']='1'
            if options.native_fls_orbit:
                env.update(B0_FLS_FRONT='1', B0_FLS_ORBIT='1', B0_FLS_PLANE='0',
                           B0_FLS_ADAPTIVE='1', B0_FLS_FIXED_UM='12000')
        if label=='svin2' and entry_trace:
            env.update(STAGE2_VIO_STATE_TRACE='1',STAGE2_VISUAL_ASSOCIATION_TRACE='1')
            if options.x_hold_replay_build:
                env.update(X_HOLD_REPLAY_SETTINGS)
        if label=='router':
            argv=[*argv,'--dispatch-on-pair']
            env['STAGE2_CALIBRATED_COVARIANCE']='1' if options.covariance_calibration=='calibrated' else '0'
        if label=='allocator':
            env['B0_ROBOT_SCENE']=str(output/'config_snapshot/robot.scn')
        if label=='stonefish':
            if industrial_live:
                argv = [*argv[:3], str(float(industrial_imu.PROFILE['physics_hz'])), *argv[4:]]
            # The phase-2 main sets STAGE1_CAPTURE_ONLY=1 in os.environ for
            # bag-only trials; live runs with operators need the Stonefish
            # spectator window actually rendered.
            if len(argv) >= 7 and str(argv[4]).isdigit() and str(argv[5]).isdigit():
                argv = [*argv[:4], os.environ.get('B0_SPECTATOR_W', '1280'),
                        os.environ.get('B0_SPECTATOR_H', '960'), argv[6], *argv[7:]]
            graphics_env={**optical_env, 'STAGE1_CAPTURE_ONLY':'0', 'STAGE1_SPECTATOR_HZ':'5'}
            env={**(env or {}), 'STAGE1_CAPTURE_ONLY':'0', 'STAGE1_SPECTATOR_HZ':'5'}
            for name,command in jobs(output,output/'config_snapshot').items():
                spawn(log,processes,name,pin_cpus(name,command),graphics_env)
            if paced:
                argv=[str(paced),*argv[1:]]
                env['STAGE4_SIM_WALL_PACE']=f'{wall_pace:.3f}'
            capture_mode = 'raw observation graph' if raw_only else 'mapping graph'
            print(f'Live Stonefish and {capture_mode} started in {output}',flush=True)
        if label == 'svin2':
            argv = wait_camera_wrap(argv, ROOT, helper=image_helper)
        argv = pin_cpus(label, argv)
        return spawn(log,processes,label,argv,env)

    runner.spawn=launch
    if not route:
        runner.TOPICS=[t for t in runner.TOPICS if t!='/bluerov2/odometry']
    if options.record_truth:
        runner.TOPICS.append('/bluerov2/odometry')
    args=['B0','svin2','1','--domain',str(options.domain),*PROFILE]
    if manual_route is not None:
        timeout=int(manual_route.TASK_SECONDS + 120)
    else:
        timeout=(int(route.TASK_SECONDS + 120) if (long_loop or wide_route is not None) else (470 if paced else 350)) if route else (170 if paced else 110)
    if raw_only and paced:
        timeout=max(timeout, int(470*.60/wall_pace))
    if entry_trace:
        timeout=int(120/wall_pace)
    profile_topics=tuple(t for t in sonar_topics if t!=FLS_TOPIC)
    record = ((FLS_TOPIC,*profile_topics,'/stage3/provisional/odometry') if raw_only
              else (*DERIVED,*RECORD,*profile_topics))
    runner.TOPICS=recording(runner.TOPICS,profile=options.sonar_profile)
    extra_topics=tuple(t for t in record if t not in sonar_topics)+tuple('/inspection/contact/'+x for x in CONTACTS)
    if options.moving_obstacle:
        extra_topics += ('/stage3/evaluation/moving_obstacle',)
    if not raw_only:
        extra_topics += ('/stage3/map/octomap_full',)
    if options.echo_pose_graph:
        extra_topics += (ECHO_POSE_GRAPH_TF_TOPIC, RTAB_TF_TOPIC)
    result = runner.main(args,output_dir=output,pilot_script=HERE/'live_opti_acoustic_survey_reference.py',
                       extra_topics=extra_topics,
                       snapshot_extra=snapshot,wall_timeout_s=timeout,full_qr_native=native)
    finish(output)
    return result


if __name__=='__main__':
    raise SystemExit(main())
