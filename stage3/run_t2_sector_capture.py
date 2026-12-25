"""Acquire real Stonefish MSIS beams for two sectors on one programmed T2 path."""

import argparse
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import time
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from t2_planar_sonar_map import ROOT, NS, read_topic, source_ns
from t2_short_range_beam import BINS as SHORT_BINS, MAX_M as SHORT_RANGE_M, PING_HZ as SHORT_PING_HZ


SOURCE = ROOT / 'evidence/phase3/T2_svin2_lateral_capture_07_failed'
BRIDGE = ROOT / '.local/stage2-sample-clock/bridge-install'
TOPIC = '/t2_sector_fixture'
STEREO = tuple(f'{TOPIC}/stereo/{eye}/{kind}' for eye in ('left', 'right')
               for kind in ('image_color', 'camera_info'))
SECTORS = {'reference': (-32, 16), 'wide': (-124, 16)}
# Predeclared fixture-only rotary windows. Bounds are based on the observed
# wide run's returns, not fed to any estimator or inferred as live policy.
STAGED_SECTOR = ((15., -63, 1), (22.2, -84, -20), (29., -120, -56))
STAGED_EXTENDED_DWELL = (STAGED_SECTOR[0], (22.65, *STAGED_SECTOR[1][1:]), STAGED_SECTOR[2])
STAGED_EXTENDED_UPPER = (STAGED_SECTOR[0], (*STAGED_SECTOR[1][:2], -12), STAGED_SECTOR[2])
# At 56 Hz try a 72-step middle leg in ~1.29 s, so even two independent
# legs plus the previous midpoint age can fit the existing 3.5 s gate.
BUDGET_PING_HZ = 56.
BUDGET_FIRST_SECTOR = (-44, 16)  # Keep the initial anchor interval above 1 s.
BUDGET_LATE_UPPER_BIN = -48
STATIC_S = 3.6
TAIL_S = 1.
# The complete +22.2…29 s mechanical epoch has no added translation velocity.
VIEWPOINT_TIMES_S = (18.9, 22.2, 29., 34.)


def viewpoint_delta(task_s, offset_ne):
    start, hold, release, stop = VIEWPOINT_TIMES_S
    if task_s <= start or task_s >= stop:
        return 0., 0.
    if hold <= task_s <= release:
        return offset_ne
    progress = ((task_s-start)/(hold-start) if task_s < hold
                else (stop-task_s)/(stop-release))
    blend = progress**2 * (3.-2.*progress)
    return offset_ne[0]*blend, offset_ne[1]*blend


def prepare(source, out, sectors, *, viewpoint_offset=None, short_range=False,
            cadence_window_budget=False, native_720p=False):
    from nav_msgs.msg import Odometry

    events = [json.loads(line) for line in (source/'pilot.jsonl').read_text().splitlines()]
    first = next(e['source_ns'] for e in events if e['event'] == 'task_started')
    last = next(e['source_ns'] for e in events if e['event'] == 'task_finished')
    raw, = (source/'raw').glob('*.db3')
    if native_720p and (source/'manifest.json').is_file():
        origin = json.loads((source/'manifest.json').read_text())
        if (origin.get('sole_topic') != '/bluerov2/odometry'
                or sha256(raw.read_bytes()).hexdigest() != origin.get('fixture_subset_sha256')):
            raise ValueError('motion-only source does not match the fixture manifest')
    with sqlite3.connect(raw.as_uri()+'?mode=ro', uri=True) as db:
        samples = read_topic(db, '/bluerov2/odometry', Odometry)
    samples = [(source_ns(m.header.stamp), m.pose.pose)
               for m in samples if m.header.frame_id == 'world_ned'
               and first <= source_ns(m.header.stamp) <= last]
    if len(samples) < 2 or samples[0][0] - first > 20_000_000:
        raise ValueError('task pose fixtures do not begin at the original task start')
    if any(not 0 < b[0]-a[0] <= 30_000_000 for a, b in zip(samples, samples[1:])):
        raise ValueError('task pose fixtures have a gap or reversed source time')
    duration = (last-first)/NS
    if viewpoint_offset is not None and duration < VIEWPOINT_TIMES_S[-1]:
        raise ValueError('source trajectory ends before the viewpoint offset returns to zero')

    snap = out / 'config_snapshot'
    snap.mkdir()
    if native_720p and (source/'manifest.json').is_file():
        shutil.copy2(source/'manifest.json', snap/'historical-motion-provenance.json')
    original = source / 'config_snapshot'
    for name in ('condition.yaml', 'robot.scn', 'seabed_u16.png', 'fastdds.xml'):
        shutil.copy2(original/name, snap)
    document = ET.parse(original/'world.scn')
    scene = document.getroot()
    if native_720p:
        water = scene.find('./environment/ocean/water')
        v = scene.find('./environment/ocean/current[@type="uniform"]/velocity')
        if water is None or water.get('jerlov') != '0.2' or v is None or (
                tuple(map(float, v.get('xyz', '').split())) != (0., .3, 0.)):
            raise ValueError('native 720p fixture requires original T2 optics and east current')
    for node in list(scene):
        if (node.tag in ('glue', 'robot', 'contact') or
                node.tag == 'include' and Path(node.get('file', '')).name == 'robot.scn'):
            scene.remove(node)
    for node in scene.findall('.//ros_subscriber'):
        for parent in scene.iter():
            if node in list(parent):
                parent.remove(node)
                break
    height = scene.find('./static[@name="seafloor"]/height_map')
    height.set('filename', str(snap/'seabed_u16.png'))

    rig = ET.SubElement(scene, 'animated', name='t2_sector_fixture', type='empty', collisions='false')
    trajectory = ET.SubElement(rig, 'trajectory', type='pwl', playback='onetime')

    def key(t, pose, delta=(0., 0.)):
        p, q = pose.position, pose.orientation
        angle = Rotation.from_quat((q.x,q.y,q.z,q.w)).as_euler('xyz')
        values = lambda v: ' '.join(format(i, '.12g') for i in v)
        ET.SubElement(trajectory, 'keypoint', time=format(t,'.9f'),
                      xyz=values((p.x+delta[0],p.y+delta[1],p.z)), rpy=values(angle))

    key(0., samples[0][1])
    # Keep the initial pose still for the same bounded inertial warm-up in both arms.
    # Then reproduce the measured task poses using 50 ms PWL knots.
    for tick, pose in samples[::5]:
        task_s = (tick-first)/NS
        key(STATIC_S + task_s, pose, viewpoint_delta(task_s, viewpoint_offset)
            if viewpoint_offset is not None else (0., 0.))
    if (len(samples)-1) % 5:
        key(STATIC_S + (samples[-1][0]-first)/NS, samples[-1][1])
    key(STATIC_S + duration + TAIL_S, samples[-1][1])
    ET.SubElement(rig, 'ros_publisher', topic=TOPIC+'/odometry')

    vehicle = ET.parse(original/'robot.scn')
    sensor = lambda name: deepcopy(vehicle.find(f'.//sensor[@name="{name}"]'))
    for name, (lo, hi) in sectors.items():
        sonar = sensor('msis')
        sonar.set('name', f'msis_{name}')
        sonar.remove(sonar.find('link'))
        sonar.find('ros_publisher').set('topic', TOPIC+f'/{name}')
        sonar.find('settings').set('rotation_min', f'{lo*.9:.1f}')
        sonar.find('settings').set('rotation_max', f'{hi*.9:.1f}')
        if short_range and name == 'staged':
            sonar.set('rate', str(BUDGET_PING_HZ if cadence_window_budget else SHORT_PING_HZ))
            sonar.find('specs').set('bins', str(SHORT_BINS))
            sonar.find('settings').set('range_max', str(SHORT_RANGE_M))
        rig.append(sonar)
    for name in ('imu','pressure'):
        node = sensor(name)
        node.remove(node.find('link'))
        node.find('ros_publisher').set('topic', TOPIC+'/'+name)
        rig.append(node)
    if native_720p:
        for eye in ('left', 'right'):
            camera = sensor('camera_'+eye)
            camera.remove(camera.find('link'))
            camera.set('rate', '10.0')
            camera.find('specs').attrib.update(resolution_x='1280', resolution_y='720')
            camera.find('ros_publisher').set('topic', f'{TOPIC}/stereo/{eye}')
            rig.append(camera)
    (snap/'world.scn').write_bytes(ET.tostring(scene, encoding='utf-8', xml_declaration=True))
    return duration


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5)


def verified_core(manifest):
    proof = json.loads(manifest.read_text())
    lib = Path(proof['library']).resolve()
    baseline = BRIDGE.parent/'core-install/lib/libStonefish.so'
    if (lib.name != baseline.name or not proof.get('runtime_marker') or not proof.get('teardown_marker')
            or sha256(lib.read_bytes()).hexdigest() != proof['library_sha256']
            or sha256(baseline.read_bytes()).hexdigest() != proof['baseline_sha256']):
        raise ValueError('render core does not match the isolated offscreen build')
    return lib, proof


def audit_fixture_stereo(out, first, end):
    # Index only CDR headers. Full 720p image payloads stay on disk.
    sys.path.insert(0, str(ROOT/'stage4'))
    sys.path.insert(0, str(ROOT / 'experiments/audits'))
    from audit_hold_stereo_profile import read_metadata

    bag, = (out/'raw').glob('*.db3')
    stamps = {}
    with sqlite3.connect(bag.as_uri()+'?mode=ro', uri=True) as db:
        for topic in STEREO:
            kind = 'info' if topic.endswith('/camera_info') else 'image'
            rows = db.execute('SELECT substr(data,1,2048),length(data) FROM messages JOIN topics '
                              'ON messages.topic_id=topics.id WHERE topics.name=? ORDER BY messages.id',
                              (topic,))
            received = []
            for prefix, size in rows:
                stamp, meta = read_metadata(prefix, size, kind)
                if not first <= stamp <= end:
                    continue
                if (meta['width'], meta['height']) != (1280, 720):
                    raise ValueError('fixture camera did not publish native 720p')
                if kind == 'image' and (meta['encoding'] != 'rgb8' or meta['step'] != 3840
                                        or not meta['payload_complete']):
                    raise ValueError('fixture camera image is incomplete or not rgb8')
                received.append(stamp)
            stamps[topic] = received
    reference = stamps[STEREO[0]]
    if len(reference) < 2 or any(other != reference for other in stamps.values()):
        raise ValueError('fixture stereo images and camera info must match by exact source stamp')
    gaps = np.diff(reference)
    if np.any(gaps <= 0) or not 9. <= (len(reference)-1)*NS/(reference[-1]-reference[0]) <= 11.:
        raise ValueError('fixture stereo cadence is outside the 10 Hz evidence window')
    return dict(image_pairs=len(reference), width=1280, height=720,
                source_hz=(len(reference)-1)*NS/(reference[-1]-reference[0]),
                longest_source_gap_s=int(max(gaps))/NS, exact_image_info_and_stereo_stamps=True)


def acquire(out, duration, domain, sectors, schedule, *, short_range=False,
            native_720p=False, render_core_probe=None):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(out/'config_snapshot/fastdds.xml'),
                      STAGE1_CAPTURE_ONLY='1', STAGE2_SAMPLE_CLOCK='1',
                      STAGE1_MSIS_ASYNC_READBACK='1', STAGE1_MSIS_EXTERNAL_PREVIEW='1',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    os.environ.pop('STAGE2_TEST_PUBLISH_DELAY_MS', None)
    # The stamped simulator interface must load its matching core, not the
    # system's stock library with a different BeamSample layout.
    libdirs = (BRIDGE/'lib', BRIDGE.parent/'core-install/lib')
    if render_core_probe:
        lib, proof = verified_core(render_core_probe)
        libdirs = (lib.parent, *libdirs)
        shutil.copy2(render_core_probe, out/'config_snapshot/render-core-provenance.json')
    env = {**os.environ, 'LD_LIBRARY_PATH': ':'.join([*map(str, libdirs), os.environ.get('LD_LIBRARY_PATH','')])}
    if native_720p:
        for name in ('STAGE4_SIM_WALL_PACE', 'STAGE4_RENDER_TICK_HZ', 'STAGE4_STEREO_POLL_HZ'):
            env.pop(name, None)
        env.update(STAGE1_CAMERA_READBACK='rgba', STAGE1_STEREO_ASYNC_READBACK='1',
                   STAGE1_MSIS_STEREO_COSCHEDULE='1', STAGE1_SPECTATOR_HZ='20')
    topics = ['/clock', TOPIC+'/odometry', TOPIC+'/imu', TOPIC+'/pressure',
              *(TOPIC+f'/{side}/last_beam' for side in sectors)]
    if native_720p:
        topics.extend(STEREO)
    sim_cmd = [str(BRIDGE/'lib/stonefish_ros2/stonefish_simulator'),
               str(ROOT/'install/share/stonefish_description'), str(out/'config_snapshot/world.scn'),
               '100.0','640','480','low','--ros-args','-r','__ns:=/stage1_sim',
               '-p','use_sim_time:=true']
    bag_cmd = ['ros2','bag','record','--storage','sqlite3','-o',str(out/'raw'),*topics]
    rclpy.init()
    observer = rclpy.create_node('t2_sector_acquisition_monitor')
    clocks = []
    wall_observed = []
    changes = []
    def observe_clock(msg):
        clocks.append(source_ns(msg.clock))
        if native_720p:
            wall_observed.append(time.monotonic_ns())
    observer.create_subscription(Clock, '/clock', observe_clock, qos_profile_sensor_data)
    if schedule:
        from stonefish_ros2.srv import SonarSettings2
        service = observer.create_client(SonarSettings2, TOPIC+'/staged/settings')
    recorder = sim = None
    try:
        with (out/'run.log').open('x', buffering=1) as log:
            log.write(f'START recorder {bag_cmd!r}\nSTART simulator {sim_cmd!r}\n')
            recorder = subprocess.Popen(bag_cmd, stdout=log, stderr=subprocess.STDOUT,
                                        env=env, start_new_session=True)
            time.sleep(.6)
            sim = subprocess.Popen(sim_cmd, stdout=log, stderr=subprocess.STDOUT,
                                   env=env, start_new_session=True)
            deadline = time.monotonic()+100.
            pending = None
            while not clocks or clocks[-1]-clocks[0] < round((STATIC_S+duration+TAIL_S)*NS):
                rclpy.spin_once(observer, timeout_sec=.1)
                if any(proc.poll() is not None for proc in (recorder,sim)):
                    raise RuntimeError(f'acquisition process exited: recorder={recorder.poll()}, Stonefish={sim.poll()}')
                if time.monotonic() >= deadline:
                    raise RuntimeError('Stonefish source clock did not reach the prescribed endpoint')
                if pending is not None and pending.done():
                    response = pending.result()
                    if response is None or not response.success:
                        raise RuntimeError('Stonefish rejected a fixture scan sector')
                    changes[-1]['ack_source_ns'] = clocks[-1]
                    log.write(f'SECTOR_APPLIED {changes[-1]}\n')
                    pending = None
                if pending is None and clocks and len(changes) < len(schedule):
                    seconds, lo, hi = schedule[len(changes)]
                    if clocks[-1]-clocks[0] >= round((STATIC_S+seconds)*NS):
                        if not service.service_is_ready():
                            raise RuntimeError('fixture scan service is missing')
                        req = SonarSettings2.Request()
                        req.range_min, req.range_max, req.gain = .75, SHORT_RANGE_M if short_range else 20., 1.1
                        req.rotation_min, req.rotation_max = lo*.9, hi*.9
                        pending = service.call_async(req)
                        changes.append(dict(requested_source_ns=clocks[-1], sector=[lo,hi]))
            if len(changes) != len(schedule) or pending is not None:
                raise RuntimeError('a programmed sector did not finish applying')
            log.write(f'END source_clock first_ns={clocks[0]} last_ns={clocks[-1]}\n')
    finally:
        stop(sim)
        stop(recorder)
        observer.destroy_node()
        rclpy.try_shutdown()
    if native_720p:
        log = (out/'run.log').read_text()
        if (sim.returncode != 0 or recorder.returncode != 0 or
                not (out/'raw/metadata.yaml').is_file()):
            raise RuntimeError(f'fixture teardown or bag sealing failed: simulator={sim.returncode}, recorder={recorder.returncode}')
        if render_core_probe and not all(proof[key] in log for key in ('runtime_marker','teardown_marker')):
            raise RuntimeError('fixture render core startup or teardown marker missing')
        pace = (clocks[-1]-clocks[0])/(wall_observed[-1]-wall_observed[0])
        start = clocks[0]+round(STATIC_S*NS)
        capture_audit = audit_fixture_stereo(out, start, start+round(duration*NS))
        capture_audit.update(source_seconds_per_wall_second=pace,
                             process_exit=dict(stonefish=sim.returncode, bag=recorder.returncode))
        (out/'capture-audit.json').write_text(json.dumps(capture_audit,indent=2)+'\n')
        if not .97 <= pace <= 1.03:
            raise RuntimeError('fixture did not sustain original wall-clock pace')
    return clocks[0], changes


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out', type=Path)
    cli.add_argument('--source', type=Path, default=SOURCE)
    cli.add_argument('--domain', type=int, default=218, choices=(218, 224))
    cli.add_argument('--staged', action='store_true')
    cli.add_argument('--extend-first-staged-dwell', action='store_true',
                     help='fixture only: delay the middle sector switch from 22.20 to 22.65 s')
    cli.add_argument('--viewpoint-offset-ne-m', nargs=2, type=float, metavar=('NORTH','EAST'),
                     help='fixture only: translate the viewpoint through the unmodified middle scan epoch')
    cli.add_argument('--extend-middle-upper-bound', action='store_true',
                     help='fixture only: move the middle upper scan turnaround from bin -20 to -12')
    cli.add_argument('--short-range-fast-pings', action='store_true',
                     help='fixture only: 8.5m fast-ping arm on the unshifted widened schedule')
    cli.add_argument('--single-staged-head', action='store_true',
                     help='fixture only: no concurrent reference head competing for render time')
    cli.add_argument('--cadence-window-budget', action='store_true',
                     help='fixture only: 56 Hz and a wider first sector to retain the original 1 s gate')
    cli.add_argument('--extend-late-upper-bound', action='store_true',
                     help='fixture only: retain more side-pillar rays at the late sector turnaround')
    cli.add_argument('--native-720p', action='store_true',
                     help='also capture source-stamped native 1280 x 720 stereo at 10 Hz')
    cli.add_argument('--render-core-probe', type=Path,
                     help='hash-pinned offscreen runtime with clean teardown, only for native 720p')
    args = cli.parse_args()
    if args.extend_first_staged_dwell and not args.staged:
        cli.error('--extend-first-staged-dwell requires --staged')
    if args.viewpoint_offset_ne_m is not None:
        if not args.staged or args.extend_first_staged_dwell:
            cli.error('--viewpoint-offset-ne-m requires the original --staged schedule')
        if not all(np.isfinite(args.viewpoint_offset_ne_m)) or not any(args.viewpoint_offset_ne_m):
            cli.error('--viewpoint-offset-ne-m requires a finite, nonzero N/E offset')
    if args.extend_middle_upper_bound and (not args.staged or args.extend_first_staged_dwell
                                           or args.viewpoint_offset_ne_m is not None):
        cli.error('--extend-middle-upper-bound requires the unshifted original --staged schedule')
    if args.short_range_fast_pings and not args.extend_middle_upper_bound:
        cli.error('--short-range-fast-pings requires --extend-middle-upper-bound')
    if args.single_staged_head and not args.staged:
        cli.error('--single-staged-head requires --staged')
    if args.cadence_window_budget and not (args.short_range_fast_pings and args.single_staged_head):
        cli.error('--cadence-window-budget requires single-head short-range capture')
    if args.extend_late_upper_bound and not args.cadence_window_budget:
        cli.error('--extend-late-upper-bound requires the cadence-budget fixture')
    if args.render_core_probe and not args.native_720p:
        cli.error('--render-core-probe requires --native-720p')
    out = args.out.resolve()
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        cli.error('choose a fresh output name')
    out.mkdir(parents=True)
    sectors = {'reference': SECTORS['reference'], 'staged': SECTORS['reference']} if args.staged else SECTORS
    if args.single_staged_head:
        sectors = {'staged': BUDGET_FIRST_SECTOR if args.cadence_window_budget else SECTORS['reference']}
    schedule = STAGED_SECTOR if args.staged else ()
    if args.extend_first_staged_dwell:
        schedule = STAGED_EXTENDED_DWELL
    if args.extend_middle_upper_bound:
        schedule = STAGED_EXTENDED_UPPER
    if args.extend_late_upper_bound:
        schedule = (*schedule[:-1], (*schedule[-1][:2], BUDGET_LATE_UPPER_BIN))
    try:
        kwargs = {'viewpoint_offset': tuple(args.viewpoint_offset_ne_m)} if args.viewpoint_offset_ne_m else {}
        short = {'short_range': True} if args.short_range_fast_pings else {}
        kwargs.update(short)
        if args.cadence_window_budget:
            kwargs['cadence_window_budget'] = True
        if args.native_720p:
            kwargs['native_720p'] = True
            short.update(native_720p=True, render_core_probe=args.render_core_probe)
        duration = prepare(args.source.resolve(), out, sectors, **kwargs)
        first_clock, changes = acquire(out, duration, args.domain, sectors, schedule, **short)
        result = dict(capture='actual_stonefish_beam_rendering', mode='programmed_sensor_fixture',
                      source=str(args.source.resolve()), first_observed_clock_ns=first_clock,
                      task_offset_s=STATIC_S, task_duration_s=duration,
                      sectors=sectors, staged_sector_changes=changes, raised_no_controller=True,
                      truth_usage='original task poses drive fixture; new poses for offline scoring only')
        if args.native_720p:
            result.update(native_720p=True, stereo_topics=STEREO,
                          capture_audit='capture-audit.json', truth_role='fixture trajectory + offline scoring only')
        if args.extend_first_staged_dwell:
            result['fixture_dwell_experiment'] = dict(original_switch_s=22.2, tested_schedule=schedule)
        if args.viewpoint_offset_ne_m is not None:
            result['fixture_viewpoint_experiment'] = dict(offset_world_north_east_m=args.viewpoint_offset_ne_m,
                transition_task_s=VIEWPOINT_TIMES_S, blend='smoothstep', tested_schedule=schedule)
        if args.extend_middle_upper_bound:
            result['fixture_turnaround_experiment'] = dict(original_middle_upper_bin=-20,
                                                          tested_schedule=schedule)
        if args.extend_late_upper_bound:
            result['fixture_late_turnaround_experiment'] = dict(original_late_upper_bin=-56,
                                                               tested_late_upper_bin=BUDGET_LATE_UPPER_BIN)
        if args.short_range_fast_pings:
            result['fixture_short_range_experiment'] = dict(ranges_m=[.75, SHORT_RANGE_M],
                native_bins=SHORT_BINS, nominal_pings_hz=BUDGET_PING_HZ
                if args.cadence_window_budget else SHORT_PING_HZ,
                arm='staged', unchanged_angular_step_deg=.9)
        (out/'acquisition.json').write_text(json.dumps(result, indent=2)+'\n')
    except Exception:
        out.rename(failed)
        raise


if __name__ == '__main__':
    main()
