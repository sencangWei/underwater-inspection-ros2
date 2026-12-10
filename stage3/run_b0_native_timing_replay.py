"""Replay the same B0 camera/IMU/pressure samples into an isolated timing build."""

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


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'stage2'))
from run_b0_vio_smoke import CAMERAS, FORBIDDEN, IMU, stop


TOPICS = (*CAMERAS, IMU, '/stage2/feedback/svin2_pressure', '/bluerov2/msis/last_beam', '/clock')
ODOM = '/stage2_vio/okvis_odometry'
QUALITY = '/stage2_vio/stage2_state_quality'
PREDICTION = '/stage2_vio/imu_prediction_shadow'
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


def replay(source,out,binary,digest,domain,trace_flags,terminated_diagnostic=False,
           record_state=False,experiment_flags=(),record_prediction=False,playback_rate=1.):
    import rclpy

    if not math.isfinite(playback_rate) or not .5<=playback_rate<=2.:
        raise ValueError('diagnostic playback rate must be in [0.5, 2]')
    if sha256(binary.read_bytes()).hexdigest()!=digest:
        raise ValueError('expected exact timing candidate hash')
    captured = json.loads((source/'summary.json').read_text())
    if (captured.get('case')!='B0' or captured.get('feedback_source')!='svin2'
            or captured.get('covariance_algorithm')!='full_target_qr'
            or (terminated_diagnostic and (captured.get('completed') or not captured.get('capture_complete')
                or not source.name.startswith('B0_svin2_cross_pipe_survey_') or not source.name.endswith('_failed')))
            or (not terminated_diagnostic and not captured.get('completed'))):
        raise ValueError('requires B0 original full-QR source with the declared acquisition status')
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
    out.mkdir()
    snapshot = out/'config_snapshot'
    snapshot.mkdir()
    cfg = snapshot/'svin2-application.yaml'
    shutil.copy2(source/'config_snapshot'/'svin2-application.yaml',cfg)
    shutil.copy2(source/'config_snapshot'/'fastdds.xml',snapshot/'fastdds.xml')
    cmd = [str(binary),*(f'config_filename:={cfg}' if a.startswith('config_filename:=') else a for a in cmd[1:])]
    player = ['ros2','bag','play',str(source/'raw'),'--delay','1','--rate',str(playback_rate),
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
    expected = dict(source=str(source),original_sha256=captured['svin2_sha256'],candidate_sha256=digest,
                    native=cmd,player=player,env={**ENV,**diagnostic},domain=domain,record_state=record_state,
                    config_sha256=sha256(cfg.read_bytes()).hexdigest(),experiment_flags=list(experiment_flags),
                    truth_or_actuation_replayed=False,terminated_diagnostic=terminated_diagnostic,
                    prediction_recorder=recorder)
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
            estimator = subprocess.Popen(cmd,env=env,stdout=nl,stderr=subprocess.STDOUT,start_new_session=True)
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
            deadline = time.monotonic()+(115 if terminated_diagnostic else 65)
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
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result['completed']


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--sha256',required=True)
    p.add_argument('--trace-flag',action='append',required=True)
    p.add_argument('--record-state',action='store_true',help='also record original-stamp native pose and quality')
    p.add_argument('--record-prediction',action='store_true',help='record the isolated native IMU prediction probe')
    p.add_argument('--playback-rate',type=float,default=1.,help='scale recorder wall time, not ROS source stamps')
    p.add_argument('--experiment-flag',action='append',default=[],help='isolated marginal experiment switch')
    p.add_argument('--terminated-diagnostic',action='store_true',
                   help='use a sealed aborted cross-pipe source for diagnosis only')
    p.add_argument('--domain',type=int,choices=(219,220,221),required=True)
    args = p.parse_args()
    out = args.out.resolve()
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        p.error('choose new output path')
    ok = False
    try:
        ok = replay(args.source.resolve(),out,args.binary.resolve(),args.sha256,args.domain,args.trace_flag,
                    args.terminated_diagnostic,args.record_state,args.experiment_flag,args.record_prediction,args.playback_rate)
    finally:
        if not ok and out.exists():
            out.rename(failed)
    raise SystemExit(0 if ok else 1)
