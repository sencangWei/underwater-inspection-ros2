"""Replay the same B0 camera/IMU/pressure samples into an isolated timing build."""

import argparse
import ast
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'stage2'))
from run_b0_vio_smoke import CAMERAS, FORBIDDEN, IMU, stop


TOPICS = (*CAMERAS, IMU, '/stage2/feedback/svin2_pressure', '/bluerov2/msis/last_beam', '/clock')
ENV = dict(ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
           OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',STAGE2_PUBLISH_COVARIANCE='1',
           STAGE2_VIO_STARTUP_MODE='supported_stationary',STAGE2_DEPTH_FACTOR_TRACE='1',
           STAGE2_MSIS_TRACE='1',STAGE2_SQRT_BACKWARD_RANK='1',
           STAGE2_SQUARE_ROOT_COVARIANCE='1',STAGE2_SQRT_FULL_TARGET_QR='1')


def replay(source,out,binary,digest,domain,trace_flag,terminated_diagnostic=False):
    import rclpy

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
    if sha256(Path(cmd[0]).read_bytes()).hexdigest()!=captured['svin2_sha256']:
        raise ValueError('source native binary no longer matches its manifest')
    if not trace_flag.startswith('STAGE2_') or not trace_flag.replace('_','').isalnum():
        raise ValueError('expected a single diagnostic environment key')
    out.mkdir()
    snapshot = out/'config_snapshot'
    snapshot.mkdir()
    cfg = snapshot/'svin2-application.yaml'
    shutil.copy2(source/'config_snapshot'/'svin2-application.yaml',cfg)
    shutil.copy2(source/'config_snapshot'/'fastdds.xml',snapshot/'fastdds.xml')
    cmd = [str(binary),*(f'config_filename:={cfg}' if a.startswith('config_filename:=') else a for a in cmd[1:])]
    player = ['ros2','bag','play',str(source/'raw'),'--delay','1',
              '--disable-keyboard-controls','--topics',*TOPICS]
    libs = [ROOT/'.local/stage2-svin2-acceptance/build',
            ROOT/'.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib']
    env = {k:v for k,v in os.environ.items() if not k.startswith('STAGE2_')}
    env.pop('FASTDDS_DEFAULT_PROFILES_FILE',None)
    env.pop('ROS_DISCOVERY_SERVER',None)
    env.update(ENV,ROS_DOMAIN_ID=str(domain),FASTRTPS_DEFAULT_PROFILES_FILE=str(snapshot/'fastdds.xml'))
    env.update({trace_flag:'1'},LD_LIBRARY_PATH=':'.join([*map(str,libs),env.get('LD_LIBRARY_PATH','')]))
    expected = dict(source=str(source),original_sha256=captured['svin2_sha256'],candidate_sha256=digest,
                    native=cmd,player=player,env={**ENV,trace_flag:'1'},domain=domain,
                    truth_or_actuation_replayed=False,terminated_diagnostic=terminated_diagnostic)
    (out/'command.json').write_text(json.dumps(expected,indent=2)+'\n')
    initial = subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1'],
                             capture_output=True,text=True,env=env,check=True,timeout=7)
    if initial.stdout.strip():
        raise RuntimeError('timing domain is not empty')
    os.environ.update({k:env[k] for k in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','RMW_IMPLEMENTATION',
                                        'FASTRTPS_DEFAULT_PROFILES_FILE')})
    rclpy.init(args=[])
    observer = rclpy.create_node('b0_native_timing_guard')
    estimator = bag = None
    issue = None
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
            for p in (bag,estimator):
                if p is not None:
                    stop(p)
            observer.destroy_node()
            rclpy.try_shutdown()
    result = dict(completed=issue is None, issue=issue,
                  process_exit=dict(native=estimator.returncode if estimator else None,
                                    player=bag.returncode if bag else None))
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result['completed']


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('--binary',type=Path,required=True)
    p.add_argument('--sha256',required=True)
    p.add_argument('--trace-flag',required=True)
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
                    args.terminated_diagnostic)
    finally:
        if not ok and out.exists():
            out.rename(failed)
    raise SystemExit(0 if ok else 1)
