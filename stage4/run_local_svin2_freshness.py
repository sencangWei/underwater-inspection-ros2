"""Replay a sealed B0 prefix using recorded ordering and source-clock pace."""
import argparse
import ast
from bisect import bisect_right
from collections import Counter, defaultdict
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import sys
import threading
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments' / 'audits'))
from audit_hold_latency import source_stamp

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'stage3'), str(ROOT/'stage2')]
from run_b0_native_timing_replay import ENV, ODOM, state_row
from run_b0_vio_smoke import CAMERAS, IMU, stop

CLOCK = '/clock'
TRUTH = '/bluerov2/odometry'
PRESSURE = '/bluerov2/pressure'
FORWARDED = '/stage2/feedback/svin2_pressure'
SONAR = '/bluerov2/msis/last_beam'
INPUTS = (CLOCK, IMU, PRESSURE, FORWARDED, SONAR, *CAMERAS)
NSEC = 1_000_000_000


def cdr_stamp(raw):
    return source_stamp(raw[:12])


def command(source, name):
    prefix = f'START {name} '
    line = next(x for x in (source/'run.log').read_text().splitlines() if x.startswith(prefix))
    args = ast.literal_eval(line.removeprefix(prefix))
    return args[3:] if args[:2] == ['taskset', '--cpu-list'] else args


def quantiles(values):
    if not values:
        return None
    data = sorted(values)
    def at(q):
        p = q*(len(data)-1)
        i = int(p)
        return round(data[i]+(data[min(i+1,len(data)-1)]-data[i])*(p-i), 3)
    return dict(n=len(data), p50=at(.5), p95=at(.95), p99=at(.99), maximum=at(1))


def main(args):
    source, out = args.source.resolve(), args.out.resolve()
    seal = json.loads((source/'summary.json').read_text())
    entry_bag = getattr(args,'entry_b0_db',None)
    if (seal['feedback_source'] != 'svin2' or not seal['capture_complete'] or seal['process_exit']['bag'] != 0):
        raise ValueError('requires a sealed SVIn2 acquisition')
    if entry_bag is None and source.name != 'B0_svin2_flat_known_fixture_07_failed':
        raise ValueError('requires sealed B0 #07 or an explicit verified B0 entry bag')
    if entry_bag is not None:
        audit=json.loads((source.parent/'capture-check.json').read_text())
        if (seal['case']!='B0' or not seal['completed'] or args.instrumented_build
                or audit.get('b0_environment',{}).get('scene_current_ned_mps')!=[0.,0.,0.]
                or audit.get('b0_environment',{}).get('jerlov')!=.1):
            raise ValueError('B0 entry tracing requires a completed clear-water, zero-current capture and the original binary')
    raw = source/'raw'
    meta = yaml.safe_load((raw/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    [part] = meta['relative_file_paths']
    db = raw/part if entry_bag is None else entry_bag.absolute()
    if (meta['storage_identifier'] != 'sqlite3' or db.name != part or db.is_symlink()
            or any(db.with_name(db.name+s).exists() for s in ('-wal', '-journal'))):
        raise ValueError('expected closed local sqlite3 source')
    if entry_bag is not None:
        expected=(raw/'SHA256SUMS').read_text().split()[0]
        digest_check=sha256()
        with db.open('rb') as f:
            for chunk in iter(lambda:f.read(4*1024*1024),b''):
                digest_check.update(chunk)
        if digest_check.hexdigest()!=expected:
            raise ValueError('B0 entry SQLite bytes do not match the source capture')
    native = command(source, 'svin2')
    digest = sha256(Path(native[0]).read_bytes()).hexdigest()
    if digest != seal['svin2_sha256']:
        raise ValueError('local binary does not match recording')
    native_env = {} if entry_bag is None else {'STAGE2_VIO_STATE_TRACE':'1','STAGE2_VISUAL_ASSOCIATION_TRACE':'1'}
    if args.instrumented_build:
        build = json.loads(args.instrumented_build.read_text())
        candidate = Path(build['candidate'])
        if (not build['passed'] or build['full_qr_parent_sha256'] != digest
                or build['full_qr_relink_sha256'] != digest
                or sha256(candidate.read_bytes()).hexdigest() != build['candidate_sha256']
                or build['environment'].get('STAGE2_B0_PIPE_LATENCY_TRACE') != '1'):
            raise ValueError('instrumentation build is not anchored to the recorded full QR build')
        native[0] = str(candidate)
        native_env = {'STAGE2_B0_PIPE_LATENCY_TRACE':'1'}
    out.mkdir()
    snap = out/'config_snapshot'
    snap.mkdir()
    for name in ('fastdds.xml', 'svin2-application.yaml'):
        shutil.copy2(source/'config_snapshot'/name, snap/name)
    native = [f'config_filename:={snap/"svin2-application.yaml"}' if x.startswith('config_filename:=') else x for x in native]
    router = command(source, 'router')
    router[router.index('--trace')+1] = str(out/'feedback.jsonl')
    router.remove('--publish-svin2-pressure')  # already recorded after forwarding
    libs = [ROOT/'.local/stage2-svin2-acceptance/build',
            ROOT/'.local/stage2-svin2-main/install-vendored-apps-metis-link/okvis_ros/lib']
    for key in tuple(os.environ):
        if key.startswith('STAGE2_') or key in ('FASTDDS_DEFAULT_PROFILES_FILE','ROS_DISCOVERY_SERVER'):
            del os.environ[key]
    os.environ.update(ENV, ROS_DOMAIN_ID=str(args.domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(snap/'fastdds.xml'),
                      LD_LIBRARY_PATH=':'.join([*map(str,libs),os.environ.get('LD_LIBRARY_PATH','')]))
    (out/'command.json').write_text(json.dumps(dict(
        sqlite=str(db), native=native, router=router, domain=args.domain,
        cpus=sorted(os.sched_getaffinity(0)), native_cpus=args.native_cpus,
        transport_cpus=args.transport_cpus, native_sha256=digest, gate_ns=250_000_000,
        pace=1, source_seconds=args.seconds, startup_seconds=args.startup_seconds,
        config_sha256=sha256((snap/'svin2-application.yaml').read_bytes()).hexdigest(),
        replay_truth=False, replay_actuation=False, env=ENV, native_only_env=native_env,
        instrumentation_manifest=str(args.instrumented_build) if args.instrumented_build else None,
        executable_sha256=sha256(Path(native[0]).read_bytes()).hexdigest(),
    ), indent=2)+'\n')

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from std_msgs.msg import String

    if args.transport_cpus:
        os.sched_setaffinity(0, args.transport_cpus)
    rclpy.init(args=[])
    node = rclpy.create_node('b0_local_freshness_diagnostic')
    events = defaultdict(list)
    now = time.monotonic_ns
    counts = Counter()
    dispatched = defaultdict(list)
    failures = []
    wall_start = [None]
    def observe(topic, stamp, item):
        events[topic].append(dict(item, source_ns=stamp, recv_wall_ns=now()))
    def odom_cb(topic):
        def read(msg):
            row = state_row(msg)
            observe(topic, row['source_ns'], row)
        return read
    def status_cb(msg):
        row = json.loads(msg.data)
        observe('status', row.get('source_ns'), row)
    node.create_subscription(Odometry, ODOM, odom_cb('native'), qos_profile_sensor_data)
    node.create_subscription(Odometry, '/stage2/feedback/odometry', odom_cb('admitted'), 16)
    node.create_subscription(String, '/stage2/feedback/status', status_cb, 16)
    uri = db.as_uri()+'?mode=ro&immutable=1'
    rows = 'SELECT topic_id,timestamp,data FROM messages WHERE timestamp BETWEEN ? AND ? ORDER BY timestamp,id'
    with sqlite3.connect(uri, uri=True) as conn:
        topics = {name:(i,kind) for i,name,kind in conn.execute('SELECT id,name,type FROM topics')}
        clock = [ (t,cdr_stamp(b)) for t,b in conn.execute(
            'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp', (topics[CLOCK][0],))]
    if any(x[1] < y[1] for x,y in zip(clock[1:],clock)):
        raise ValueError('source clock reverses')
    times, ticks = zip(*clock)
    first = ticks[0]
    ending = first + round(args.seconds*NSEC)
    stop_at = min(bisect_right(ticks, ending), len(ticks)-1)
    last = times[stop_at]
    def tick_at(record_wall):
        i = max(0,min(bisect_right(times,record_wall)-1,len(times)-2))
        return ticks[i]+round((record_wall-times[i])*(ticks[i+1]-ticks[i])/(times[i+1]-times[i]))
    names = {topics[name][0]:name for name in (INPUTS if entry_bag is not None else (*INPUTS,TRUTH))}
    # Source metadata offers reliable/volatile for the sensors and best
    # effort/volatile for /clock. Native inputs require reliable.
    pubs = {name:node.create_publisher(get_message(topics[name][1]),name,
                                       qos_profile_sensor_data if name == CLOCK else 10)
            for name in INPUTS}
    # Avoid loading the other large raw topics or materializing a second bag.
    sql = rows.replace('ORDER BY', f'AND topic_id IN ({",".join(map(str,names))}) ORDER BY')
    with sqlite3.connect(uri, uri=True) as conn:
        raster = {}
        for name in CAMERAS:
            sample, = conn.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 1',
                                   (topics[name][0],)).fetchone()
            message = deserialize_message(sample,get_message(topics[name][1]))
            raster[name] = dict(width=message.width,height=message.height,encoding=message.encoding)
            expected_size=(640,480) if entry_bag is not None else (1280,720)
            if (message.width,message.height) != expected_size:
                raise ValueError(f'{name} is not the expected recorded raster {expected_size}')
        truth = [] if entry_bag is not None else [state_row(deserialize_message(b,Odometry)) for (b,) in conn.execute(
            'SELECT data FROM messages WHERE timestamp BETWEEN ? AND ? AND topic_id=? ORDER BY timestamp',
            (times[0],last,topics[TRUTH][0]))]
    def stream():
        try:
            with sqlite3.connect(uri, uri=True) as conn:
                wall_start[0] = now()+200_000_000
                for topic, ts, blob in conn.execute(sql,(times[0],last)):
                    name = names[topic]
                    target = tick_at(ts)
                    if name == TRUTH or target > ending:
                        continue
                    stamp = cdr_stamp(blob)
                    remaining = target-first+wall_start[0]-now()
                    if remaining>0:
                        time.sleep(remaining/NSEC)
                    pubs[name].publish(blob)
                    dispatched[name].append(dict(source_ns=stamp,schedule_src_ns=target,wall_ns=now()))
                    counts[name]+=1
        except BaseException as e:
            failures.append(e)

    processes = []
    try:
        for name,cmd,cpus in [('svin2',native,args.native_cpus),('router',router,[])]:
            with (out/f'{name}.log').open('w') as log:
                prefix = ['taskset','-c',','.join(map(str,cpus))] if cpus else []
                processes.append(subprocess.Popen(prefix+cmd, stdout=log, stderr=subprocess.STDOUT,
                                                  start_new_session=True,
                                                  env={**os.environ,**(native_env if name=='svin2' else {})}))
        deadline = now()+10*NSEC
        while min(pub.get_subscription_count() for pub in pubs.values())==0:
            if now()>deadline or any(p.poll() is not None for p in processes):
                raise RuntimeError(f'input discovery failed: {[(n,p.get_subscription_count()) for n,p in pubs.items()]}')
            rclpy.spin_once(node,timeout_sec=.05)
        # Also give the observers time to finish reader discovery.
        until = now()+400_000_000
        while now()<until:
            rclpy.spin_once(node,timeout_sec=.03)
        thread = threading.Thread(target=stream)
        thread.start()
        while thread.is_alive():
            rclpy.spin_once(node,timeout_sec=.02)
        thread.join()
        until = now()+NSEC
        while now()<until:
            rclpy.spin_once(node,timeout_sec=.03)
        if failures:
            raise failures[0]
        if any(p.poll() is not None for p in processes):
            raise RuntimeError('native or router exited during trial')
    finally:
        for process in reversed(processes):
            stop(process)
        node.destroy_node()
        rclpy.shutdown()
    (out/'trace.json').write_text(json.dumps(dict(events=events,inputs=dispatched,truth=truth,
        wall_start_ns=wall_start[0], first_source_ns=first, input_counts=counts,
        last_source_ns=ending, score_start_ns=first+round(args.startup_seconds*NSEC),
        raster=raster)))
    print(f'{dict(counts)} outputs {[(k,len(v)) for k,v in events.items()]}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--domain', type=int, required=True)
    parser.add_argument('--seconds', type=float, default=24)
    parser.add_argument('--startup-seconds', type=float, default=7)
    parser.add_argument('--native-cpus', type=lambda x:list(map(int,x.split(','))), default=[])
    parser.add_argument('--transport-cpus', type=lambda x:list(map(int,x.split(','))), default=[])
    parser.add_argument('--instrumented-build', type=Path)
    parser.add_argument('--entry-b0-db', type=Path, help='verified B0 clear-water entry SQLite, with native tracing and no truth read')
    args = parser.parse_args()
    if not 0 <= args.startup_seconds < args.seconds:
        parser.error('startup window must be inside slice')
    if not set(args.native_cpus+args.transport_cpus) <= os.sched_getaffinity(0):
        parser.error('affinity must stay inside the trial CPU envelope')
    main(args)
