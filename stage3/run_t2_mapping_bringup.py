"""Exercise estimate -> map end to end, with precision acceptance kept separate."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[1]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from contextlib import ExitStack
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import yaml

from audit_b0_live_rtabmap import GRID, INFO, POSE, STATUS, rows, stamp_log, task_window
from local_mapping_odom import admitted_stamp
from run_b0_live_rtabmap import RUNTIME, mapping_jobs, runtime_environment
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC, RECORD_TOPICS, SONAR_OUTPUT, config_for, metadata_counts, stop
from score_rtab_update_rate import bag_at

ROOT = Path(__file__).resolve().parents[1]
RECORDED = (*RECORD_TOPICS, OCTOMAP_3D_TOPIC, SONAR_OUTPUT, STATUS, '/stage2/feedback/odometry')


def audit(source, out):
    from rclpy.serialization import deserialize_message
    from rtabmap_msgs.msg import Info
    from std_msgs.msg import String

    from local_mapping_odom import source_ns

    lo, hi, _, _ = task_window(source)
    with bag_at(out) as db:
        admitted = {tick for _, blob in rows(db, STATUS)
                    if (tick:=admitted_stamp(json.loads(deserialize_message(blob,String).data))) is not None
                    and lo<=tick<=hi}
        topics = (POSE, GRID, INFO, OCTOMAP_3D_TOPIC, SONAR_OUTPUT, '/stage2/feedback/odometry')
        ticks = {topic:set(stamp_log(db,topic,lo,hi)[0]) for topic in topics}
        task_infos = [m for _,blob in rows(db,INFO)
                      if lo<=source_ns((m:=deserialize_message(blob,Info)).header.stamp)<=hi]
    if not ticks[POSE] <= admitted & ticks['/stage2/feedback/odometry']:
        raise ValueError('relayed maps used a pose without exact-stamp Stage 2 admission and odometry')
    if not (ticks[GRID]|ticks[INFO]|ticks[OCTOMAP_3D_TOPIC]) <= ticks[POSE]:
        raise ValueError('a native map stamp lacks a relayed pose')
    return dict(task_s=(hi-lo)/1e9, task_admitted=len(admitted),
                task_outputs={topic:len(ts) for topic,ts in ticks.items()},
                global_loop_stamps=len({source_ns(m.header.stamp) for m in task_infos if m.loop_closure_id>0}),
                proximity_stamps=len({source_ns(m.header.stamp) for m in task_infos if m.proximity_detection_id>0}),
                mapping_chain_exercised=bool(ticks[POSE] and ticks[INFO] and ticks[OCTOMAP_3D_TOPIC]),
                truth_in_input=False, precision_acceptance=False, actuator_output=False)


def run(source, out, build, domain):
    build_meta = json.loads(build.read_text())
    binary = Path(build_meta['candidate']).resolve()
    digest = build_meta['candidate_sha256']
    if (not build_meta['passed'] or build_meta['only_replaced_archive_members']!=['Map.cpp.o']
            or sha256(binary.read_bytes()).hexdigest()!=digest):
        raise ValueError('requires verified isolated full-QR candidate')
    if json.loads((source/'summary.json').read_text())['feedback_source']!='svin2':
        raise ValueError('requires original SVIn2 T2 capture')
    out.mkdir()
    snap = out/'config_snapshot'
    snap.mkdir()
    (out/'stage3_observer').mkdir()
    for name in ('robot.scn','condition.yaml','fastdds.xml'):
        shutil.copy2(source/'config_snapshot'/name,snap/name)
    shutil.copy2(source/'pilot.jsonl',out/'pilot.jsonl')
    shutil.copy2(build,snap/'native-build.json')
    (snap/'rtabmap.yaml').write_text(yaml.safe_dump(config_for('linear-half-2hz',octomap_raytrace=True)))
    env = dict(os.environ,**runtime_environment(RUNTIME))
    env.pop('FASTDDS_DEFAULT_PROFILES_FILE',None)
    env.pop('ROS_DISCOVERY_SERVER',None)
    env.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(snap/'fastdds.xml'),ROS_LOG_DIR=str(out/'roslogs'),
               OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    cmds = mapping_jobs(out,snap)
    cmds['feedback'] = [sys.executable,str(ROOT/'stage2/feedback_contract_node.py'),
                        '--feedback-source','svin2','--svin2-status','/stage2_vio/stage2_state_quality',
                        '--allow-status-covariance','--trace',str(out/'feedback-trace.jsonl')]
    cmds['recorder'] = ['ros2','bag','record','-s','sqlite3','-o',str(out/'derived'),*RECORDED]
    cmds['replay'] = [sys.executable,str(ROOT/'stage3/run_t2_window_replay.py'),str(source),str(out/'estimator'),
                      '--frames','20','--domain',str(domain),'--paired-native-sha256',digest,
                      '--paired-native-binary',str(binary),'--paired-marginals','full-target-qr','--mapping-input']
    meta = dict(source=str(source),domain=domain,commands=cmds,record_topics=RECORDED,
                scope='mapping integration, accuracy unaccepted, actuation disconnected')
    processes = {}
    with ExitStack() as stack:
        try:
            def nodes():
                result = subprocess.run(['ros2','node','list','--no-daemon','--spin-time','1'],
                                        env=env,capture_output=True,text=True,timeout=6,check=True)
                return set(result.stdout.split())
            if nodes():
                raise RuntimeError('mapping replay requires an empty isolated ROS domain')
            def start(name):
                sink = stack.enter_context((out/f'{name}.log').open('x',buffering=1))
                processes[name] = subprocess.Popen(cmds[name],env=env,stdout=sink,stderr=subprocess.STDOUT,
                                                    stdin=subprocess.DEVNULL,start_new_session=True)
            for name in ('stage3_inputs','rtabmap','stage3_observer','feedback','recorder'):
                start(name)
            deadline = time.monotonic()+12
            required = {'/stage2_feedback_contract','/stage3/map/rtabmap',
                        '/stage3_live_graph_probe','/rosbag2_recorder'}
            while not required <= nodes():
                if any(p.poll() is not None for p in processes.values()) or time.monotonic()>deadline:
                    raise RuntimeError('mapping graph did not become ready')
            start('replay')
            deadline = time.monotonic()+110
            while processes['replay'].poll() is None:
                if any(p.poll() is not None for n,p in processes.items() if n!='replay') or time.monotonic()>deadline:
                    raise RuntimeError('required node stopped or bounded replay timed out')
                time.sleep(.1)
            if processes['replay'].returncode:
                raise RuntimeError('native sensor replay failed')
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            meta['error'] = str(exc)
        finally:
            meta['process_exit'] = {name:stop(processes[name]) for name in
                ('replay','feedback','stage3_observer','rtabmap','stage3_inputs','recorder') if name in processes}
            bag = out/'derived/metadata.yaml'
            if bag.is_file():
                meta['recorded_counts'] = metadata_counts(bag)
            (out/'run_metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
    if meta.get('error') or any(meta['process_exit'].values()):
        return False
    report = audit(source,out)
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return report['mapping_chain_exercised']


if __name__=='__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('native_build',type=Path)
    p.add_argument('--domain',type=int,choices=(220,221),required=True)
    args = p.parse_args()
    out, failed = args.output.resolve(), args.output.resolve().with_name(args.output.name+'_failed')
    if out.exists() or failed.exists():
        p.error('use a fresh output path')
    ok = False
    try:
        ok = run(args.source.resolve(),out,args.native_build.resolve(),args.domain)
    finally:
        if not ok and out.exists():
            out.rename(failed)
    sys.exit(0 if ok else 1)
