"""Replay original B0 or opt-in T5 inputs into an isolated native timing build."""

import argparse
import ast
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'stage2'))
from run_b0_vio_smoke import CAMERAS, FORBIDDEN, IMU, stop


TOPICS = (*CAMERAS, IMU, '/stage2/feedback/svin2_pressure', '/bluerov2/msis/last_beam', '/clock')
ODOM = '/stage2_vio/okvis_odometry'
QUALITY = '/stage2_vio/stage2_state_quality'
PREDICTION = '/stage2_vio/imu_prediction_shadow'
STRICT_VISUAL_TEMPORAL = 'STAGE2_VIO_FAIL_CLOSED_TEMPORAL'
ENV = dict(ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
           OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',STAGE2_PUBLISH_COVARIANCE='1',
           STAGE2_VIO_STARTUP_MODE='supported_stationary',STAGE2_DEPTH_FACTOR_TRACE='1',
           STAGE2_MSIS_TRACE='1',STAGE2_SQRT_BACKWARD_RANK='1',
           STAGE2_SQUARE_ROOT_COVARIANCE='1',STAGE2_SQRT_FULL_TARGET_QR='1')


def state_row(message):
    pos, q = message.pose.pose.position, message.pose.pose.orientation
    v, w = message.twist.twist.linear, message.twist.twist.angular
    stamp = message.header.stamp
    return dict(source_ns=stamp.sec*1_000_000_000+stamp.nanosec,
                frame=message.header.frame_id, child=message.child_frame_id,
                position=(pos.x,pos.y,pos.z), quaternion=(q.x,q.y,q.z,q.w),
                linear=(v.x,v.y,v.z), angular=(w.x,w.y,w.z))


def diagnostic_environment(trace_flags, experiment_flags):
    keys = list(trace_flags)+list(experiment_flags)
    if (not trace_flags or len(set(keys))!=len(keys) or set(ENV)&set(keys)
            or any(not re.fullmatch(r'STAGE2_[A-Z0-9_]+_TRACE',k) for k in trace_flags)
            or any(not re.fullmatch(r'STAGE2_B0_MARGINAL_[A-Z0-9_]+',k) for k in experiment_flags)):
        raise ValueError('expected unique explicit trace keys and isolated marginal experiment switches')
    return dict.fromkeys(keys,'1')


def peak_rss_kib(process):
    if process is None:
        return None
    try:
        text = Path(f'/proc/{process.pid}/status').read_text()
    except OSError:
        return None
    match = re.search(r'^VmHWM:\s+(\d+) kB$',text,re.MULTILINE)
    return int(match[1]) if match else None


def validate_acquisition(source, captured, case, terminated_diagnostic, *, pillar_prefix=False):
    same_source = (captured.get('case') == case and captured.get('feedback_source') == 'svin2'
                   and captured.get('covariance_algorithm') == 'full_target_qr')
    if case == 'B0':
        if pillar_prefix and terminated_diagnostic:
            if not (same_source and captured.get('completed') is False
                    and captured.get('capture_complete') is True and captured.get('process_exit',{}).get('bag') == 0
                    and re.fullmatch(r'B0_svin2_rear_pillar_survey_[0-9]+_failed',source.name)):
                raise ValueError('requires sealed interrupted B0 pillar capture')
            return
        if (not same_source
                or (terminated_diagnostic and (captured.get('completed') or not captured.get('capture_complete')
                    or not source.name.startswith('B0_svin2_cross_pipe_survey_') or not source.name.endswith('_failed')))
                or (not terminated_diagnostic and not captured.get('completed'))):
            raise ValueError('requires B0 original full-QR source with the declared acquisition status')
        return
    completion_expected = not terminated_diagnostic
    if (case != 'T5' or not same_source or captured.get('capture_complete') is not True
            or captured.get('process_exit', {}).get('bag') != 0
            or not re.fullmatch(r'T5_svin2_hold_smoke_[0-9]+(?:_failed)?', source.name)
            or source.name.endswith('_failed') != terminated_diagnostic
            or captured.get('completed') is not completion_expected):
        raise ValueError('requires sealed T5 full-QR SVIn2 hold; use --terminated-diagnostic for an explicitly failed source')
    raw = source/'raw'
    meta = yaml.safe_load((raw/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta.get('storage_identifier') != 'sqlite3':
        raise ValueError('requires a sealed SQLite3 T5 bag')
    parts = meta['relative_file_paths']
    if not parts or any(not isinstance(name, str) or Path(name).name != name or not name.endswith('.db3')
                        or not (raw/name).is_file() or (raw/name).is_symlink()
                        or any((raw/(name + suffix)).exists() for suffix in ('-wal', '-journal'))
                        for name in parts):
        raise ValueError('T5 bag has missing, external, or apparently open storage parts')
    counts = {row['topic_metadata']['name']:row['message_count'] for row in meta['topics_with_message_count']}
    if any(counts.get(topic, 0) <= 0 for topic in TOPICS):
        raise ValueError('T5 bag is missing recorded camera, IMU, pressure, sonar or clock input')


def supported_sim_bias_config(source, captured, case, original):
    """Isolate the initial simulated IMU bias prior, not a hardware calibration."""
    from xml.etree import ElementTree

    fixture = ElementTree.parse(source/'config_snapshot'/'world.scn').find(
        ".//glue[@name='stage2_comparison_support']")
    if (case != 'T5' or fixture is None or fixture.get('activated') != 'true'
            or captured.get('sim_imu_density') is not True or captured.get('imu_noise_vectors') is not True):
        raise ValueError('simulated bias prior requires the verified initially supported T5 noise profile')
    for old, new in (('  sigma_bg: 0.03\n','  sigma_bg: 0.0003\n'),
                     ('  sigma_ba: 0.1\n','  sigma_ba: 0.005\n')):
        if original.count(old) != 1:
            raise ValueError('captured simulation bias prior does not match the existing diagnostic')
        original = original.replace(old,new,1)
    return original


def replay_inputs(source, case, terminated_diagnostic, b0_prefix):
    if b0_prefix is None:
        return source/'raw'
    if case != 'B0' or (terminated_diagnostic and not source.name.startswith('B0_svin2_rear_pillar_survey_')):
        raise ValueError('prefix replay requires B0 or a sealed pillar diagnostic')
    inputs = Path(b0_prefix).resolve()
    metadata = yaml.safe_load((inputs/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    rows = metadata['topics_with_message_count']
    if (len(rows) != len(TOPICS) or {r['topic_metadata']['name'] for r in rows
                                    if r['message_count'] > 0} != set(TOPICS)):
        raise ValueError('prefix must contain only the six recorded estimator inputs')
    return inputs


def playback_timeout_s(terminated_diagnostic, b0_prefix, playback_rate):
    """Keep the same source-time allowance for slow diagnostic prefixes."""
    budget = 115 if terminated_diagnostic else 65
    return budget / playback_rate if b0_prefix is not None and playback_rate < 1 else budget


def audit_fixture_window(log, duration_ms, start, release):
    """Accept only a single, strictly pre-release simulated support interval."""
    markers = [tuple(map(int, m)) for m in re.findall(
        r'\[STAGE2_BENCH_FIXTURE\] source_ns=(\d+) first_imu_ns=(\d+) cutoff_ns=(\d+)', log)]
    if not markers or duration_ms not in (3000, 5500):
        raise ValueError('missing fixture evidence or unsupported duration')
    first = markers[0][1]
    cutoff = first + duration_ms * 1_000_000
    times = [t for t, _, _ in markers]
    if (not start <= first < cutoff < release or times != sorted(set(times))
            or any((a, b) != (first, cutoff) or not first <= t < cutoff for t, a, b in markers)):
        raise ValueError('inconsistent fixture timestamps or support release boundary')
    return dict(constrained_frames=len(times), first_imu_ns=first, cutoff_ns=cutoff,
                last_constrained_ns=times[-1], release_ns=release)


def replay(source,out,binary,digest,domain,trace_flags,terminated_diagnostic=False,
           record_state=False,experiment_flags=(),record_prediction=False,playback_rate=1., *,
           case='B0', strict_visual_temporal=False, supported_sim_bias=False, b0_prefix=None,
           pillar_iteration_probe=None, pillar_accel_prior=False, pillar_adaptive=False, pillar_gyro_prior=False,
           pillar_fixture_ms=0):
    import rclpy

    if not math.isfinite(playback_rate) or not .5<=playback_rate<=2.:
        raise ValueError('diagnostic playback rate must be in [0.5, 2]')
    if sha256(binary.read_bytes()).hexdigest()!=digest:
        raise ValueError('expected exact timing candidate hash')
    captured = json.loads((source/'summary.json').read_text())
    validate_acquisition(source, captured, case, terminated_diagnostic, pillar_prefix=b0_prefix is not None)
    old = next(r for r in (source/'run.log').read_text().splitlines() if r.startswith('START svin2 '))
    cmd = ast.literal_eval(old.removeprefix('START svin2 '))
    # Affinity identifiers in captures are host-local, not part of the binary
    # input contract. Replay with the candidate on this host's own CPU set.
    if cmd[:2]==['taskset','--cpu-list'] and len(cmd)>3 and re.fullmatch(r'[0-9,-]+',cmd[2]):
        cmd=cmd[3:]
    if sha256(Path(cmd[0]).read_bytes()).hexdigest()!=captured['svin2_sha256']:
        raise ValueError('source native binary no longer matches its manifest')
    diagnostic = diagnostic_environment(trace_flags,experiment_flags)
    if record_prediction:
        diagnostic['STAGE2_IMU_PREDICTION_SHADOW']='1'
    original_cfg = source/'config_snapshot'/'svin2-application.yaml'
    changed_cfg = (supported_sim_bias_config(source,captured,case,original_cfg.read_text())
                   if supported_sim_bias else None)
    if pillar_iteration_probe is not None and pillar_iteration_probe not in (4,6,8,12,20):
        raise ValueError('expected a 4, 6, 8, 12 or 20 step pillar diagnostic')
    if pillar_adaptive and (pillar_iteration_probe != 8 or pillar_accel_prior):
        raise ValueError('adaptive replay requires an isolated 4 to 8 step probe')
    if pillar_gyro_prior and (pillar_iteration_probe != 8 or pillar_accel_prior or pillar_adaptive):
        raise ValueError('gyro prior requires an isolated eight-step pillar replay')
    if pillar_accel_prior and not pillar_iteration_probe:
        raise ValueError('accelerometer prior requires an isolated pillar iteration probe')
    if pillar_iteration_probe:
        if not (case == 'B0' and b0_prefix is not None and not supported_sim_bias and not strict_visual_temporal
                and re.fullmatch(r'B0_svin2_rear_pillar_survey_[0-9]+(?:_failed)?',source.name)
                and source.name.endswith('_failed') == terminated_diagnostic
                and captured.get('capture_complete') is True and captured.get('process_exit',{}).get('bag') == 0):
            raise ValueError('iteration probe requires a sealed pillar diagnostic prefix')
    out.mkdir()
    snapshot = out/'config_snapshot'
    snapshot.mkdir()
    cfg = snapshot/'svin2-application.yaml'
    if changed_cfg is None:
        shutil.copy2(original_cfg,cfg)
    else:
        cfg.write_text(changed_cfg)
    if pillar_iteration_probe:
        from run_b0_multiview_survey import apply_pillar_iteration_probe
        apply_pillar_iteration_probe(cfg, steps=pillar_iteration_probe, adaptive=pillar_adaptive)
        if pillar_gyro_prior:
            from run_b0_multiview_survey import apply_b0_bias_prior
            apply_b0_bias_prior(cfg, gyro_only=True)
        if pillar_accel_prior:
            text = cfg.read_text()
            if text.count('  sigma_ba: 0.1\n') != 1 or len(re.findall(r'^ *sigma_ba:',text,re.M)) != 1:
                raise ValueError('unexpected initial accelerometer prior')
            cfg.write_text(text.replace('  sigma_ba: 0.1\n','  sigma_ba: 0.002\n'))
    shutil.copy2(source/'config_snapshot'/'fastdds.xml',snapshot/'fastdds.xml')
    cmd = [str(binary),*(f'config_filename:={cfg}' if a.startswith('config_filename:=') else a for a in cmd[1:])]
    inputs = replay_inputs(source, case, terminated_diagnostic, b0_prefix)
    player = ['ros2','bag','play',str(inputs),'--delay','1','--rate',str(playback_rate),
              '--disable-keyboard-controls','--topics',*TOPICS]
    pred_bag=out/'prediction_raw'
    recorder=['ros2','bag','record','-s','sqlite3','-o',str(pred_bag),
              '/clock',IMU,ODOM,QUALITY,PREDICTION] if record_prediction else None
    libs = [ROOT/'.local/stage2-svin2-acceptance/build',
            ROOT/'.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib']
    env = {k:v for k,v in os.environ.items() if not k.startswith('STAGE2_')}
    env.pop('FASTDDS_DEFAULT_PROFILES_FILE',None)
    env.pop('ROS_DISCOVERY_SERVER',None)
    env.update(ENV,ROS_DOMAIN_ID=str(domain),FASTRTPS_DEFAULT_PROFILES_FILE=str(snapshot/'fastdds.xml'))
    env.update(diagnostic,LD_LIBRARY_PATH=':'.join([*map(str,libs),env.get('LD_LIBRARY_PATH','')]))
    native_only = {STRICT_VISUAL_TEMPORAL:'1'} if strict_visual_temporal else {}
    if pillar_fixture_ms:
        from run_b0_multiview_survey import b1_pinned_prefix_provenance
        if case != 'B0' or not pillar_iteration_probe or b0_prefix is None:
            raise ValueError('fixture replay requires a B0 pillar diagnostic prefix')
        b1_pinned_prefix_provenance(source/'config_snapshot/world.scn', digest)
        events = [json.loads(line) for line in (source/'pilot.jsonl').read_text().splitlines()]
        support_start, = [e['source_ns'] for e in events if e['event']=='run_started']
        release, = [e['source_ns'] for e in events if e['event']=='support_release_requested']
        if release-support_start < 6_000_000_000:
            raise ValueError('short physical support window')
        flags = {3000:'verified_fixture_prefix_3s', 5500:'verified_fixture_prefix_5500ms'}
        if pillar_fixture_ms not in flags:
            raise ValueError('unsupported fixture duration')
        native_only['STAGE2_VIO_BENCH_PINNED'] = flags[pillar_fixture_ms]
    expected = dict(source=str(source),original_sha256=captured['svin2_sha256'],candidate_sha256=digest,
                    native=cmd,player=player,env={**ENV,**diagnostic},domain=domain,record_state=record_state,
                    config_sha256=sha256(cfg.read_bytes()).hexdigest(),experiment_flags=list(experiment_flags),
                    truth_or_actuation_replayed=False,terminated_diagnostic=terminated_diagnostic,
                    prediction_recorder=recorder)
    if b0_prefix is not None:
        expected['diagnostic_prefix'] = str(inputs)
    if pillar_iteration_probe:
        expected.update(pillar_iteration_probe=pillar_iteration_probe, original_config_sha256=sha256(original_cfg.read_bytes()).hexdigest())
    if pillar_accel_prior:
        expected['pillar_sigma_ba'] = 0.002
    if pillar_gyro_prior:
        expected['pillar_sigma_bg'] = 0.0002
    if pillar_adaptive:
        expected['pillar_adaptive_min_iterations']=4
    if case!='B0' or native_only:
        expected.update(case=case,native_only_env=native_only)
    if supported_sim_bias:
        expected.update(supported_sim_bias=True, original_config_sha256=sha256(original_cfg.read_bytes()).hexdigest())
    (out/'command.json').write_text(json.dumps(expected,indent=2)+'\n')
    initial = subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1'],
                             capture_output=True,text=True,env=env,check=True,timeout=7)
    if initial.stdout.strip():
        raise RuntimeError('timing domain is not empty')
    os.environ.update({k:env[k] for k in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION',
                                        'FASTRTPS_DEFAULT_PROFILES_FILE')})
    rclpy.init(args=[])
    observer = rclpy.create_node('b0_native_timing_guard')
    state,quality = [],[]
    if record_state:
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        observer.create_subscription(Odometry,ODOM,lambda m:state.append(state_row(m)),qos_profile_sensor_data)
        observer.create_subscription(String,QUALITY,lambda m:quality.append(json.loads(m.data)),64)
    estimator = bag = recording = None
    issue = None
    peak = None
    with (out/'native.log').open('x') as nl, (out/'player.log').open('x') as pl:
        try:
            estimator = subprocess.Popen(cmd,env={**env,**native_only},stdout=nl,
                                         stderr=subprocess.STDOUT,start_new_session=True)
            def check():
                if estimator.poll() is not None or any(observer.count_publishers(t) for t in FORBIDDEN):
                    raise RuntimeError('unexpected exit or forbidden publisher')
            deadline = time.monotonic()+12
            while not all(observer.count_subscribers(t) for t in (*CAMERAS,IMU)):
                check()
                if time.monotonic()>=deadline:
                    raise RuntimeError('camera/IMU subscriptions did not become ready')
                rclpy.spin_once(observer,timeout_sec=.05)
            if recorder:
                with (out/'recorder.log').open('x') as rl:
                    recording=subprocess.Popen(recorder,env=env,stdout=rl,stderr=subprocess.STDOUT,start_new_session=True)
                deadline=time.monotonic()+8
                while not observer.count_subscribers(PREDICTION):
                    check()
                    if recording.poll() is not None or time.monotonic()>=deadline:
                        raise RuntimeError('prediction recorder did not discover the native topic')
                    rclpy.spin_once(observer,timeout_sec=.05)
            bag = subprocess.Popen(player,env=env,stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            deadline = time.monotonic() + playback_timeout_s(terminated_diagnostic, b0_prefix, playback_rate)
            while bag.poll() is None:
                check()
                if time.monotonic()>=deadline:
                    raise RuntimeError('bounded replay timed out')
                rclpy.spin_once(observer,timeout_sec=.05)
            if bag.returncode:
                raise RuntimeError(f'bag player exit {bag.returncode}')
            until = time.monotonic()+1.5
            while time.monotonic()<until:
                check()
                rclpy.spin_once(observer,timeout_sec=.05)
        except (OSError,RuntimeError) as error:
            issue = str(error)
        finally:
            peak = peak_rss_kib(estimator)
            for p in (bag,estimator,recording):
                if p is not None:
                    stop(p)
            observer.destroy_node()
            rclpy.try_shutdown()
    result = dict(completed=issue is None, issue=issue,native_peak_rss_kib=peak,
                  process_exit=dict(native=estimator.returncode if estimator else None,
                                    player=bag.returncode if bag else None))
    if record_state:
        for name,rows in (('native-state',state),('native-quality',quality)):
            with (out/(name+'.jsonl')).open('x') as f:
                for row in rows:
                    f.write(json.dumps(row,allow_nan=False)+'\n')
        result['state_count'],result['quality_count'] = len(state),len(quality)
        if not state or not quality:
            result.update(completed=False,issue=issue or 'missing recorded state or quality')
    if record_prediction:
        result['process_exit']['prediction_recorder']=recording.returncode if recording else None
        if not (pred_bag/'metadata.yaml').is_file() or not recording or recording.returncode!=0:
            result.update(completed=False,issue=issue or 'prediction bag did not seal cleanly')
    if pillar_fixture_ms:
        try:
            result['fixture'] = audit_fixture_window(
                (out/'native.log').read_text(errors='replace'), pillar_fixture_ms, support_start, release)
        except (OSError, ValueError) as error:
            result.update(completed=False, issue=issue or str(error))
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result['completed']


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--case',choices=('B0','T5'),default='B0')
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--sha256',required=True)
    p.add_argument('--trace-flag',action='append',required=True)
    p.add_argument('--record-state',action='store_true',help='also record original-stamp native pose and quality')
    p.add_argument('--record-prediction',action='store_true',help='record the isolated native IMU prediction probe')
    p.add_argument('--playback-rate',type=float,default=1.,help='scale recorder wall time, not ROS source stamps')
    p.add_argument('--experiment-flag',action='append',default=[],help='isolated marginal experiment switch')
    p.add_argument('--terminated-diagnostic',action='store_true',
                   help='use a sealed aborted B0 cross-pipe or T5 hold source for diagnosis only')
    p.add_argument('--strict-visual-temporal',action='store_true',
                   help='explicit A/B arm using the native fail-closed visual temporal gate')
    p.add_argument('--supported-sim-bias',action='store_true',
                   help='diagnosis only: use the existing supported-simulator initial IMU bias priors')
    p.add_argument('--domain',type=int,choices=(219,220,221),required=True)
    args = p.parse_args()
    out = args.out.resolve()
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        p.error('choose new output path')
    ok = False
    try:
        ok = replay(args.source.resolve(),out,args.binary.resolve(),args.sha256,args.domain,args.trace_flag,
                    args.terminated_diagnostic,args.record_state,args.experiment_flag,args.record_prediction,
                    args.playback_rate,case=args.case,strict_visual_temporal=args.strict_visual_temporal,
                    supported_sim_bias=args.supported_sim_bias)
    finally:
        if not ok and out.exists():
            out.rename(failed)
    raise SystemExit(0 if ok else 1)
