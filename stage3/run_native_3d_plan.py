"""Probe a recorded native 3D map without publishing transforms or control."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools/export'))
from export_b0_octomap_3d import RUNTIME, check_native_file, last_map
from project_guarded_native_b0 import bag_parts, compile_decoder
from run_b0_rtab_rate_replay import OCTOMAP_3D_TOPIC

STAGE4 = Path(__file__).resolve().parents[1]/'stage4'
sys.path.insert(0, str(STAGE4))
from import_octomap_leaves import load_leaves
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN


CLEARANCE_M = .55
FLIP = np.array([1., -1., -1.])


def query(volume, start, goal, *, fixed=False, cert=None):
    cert = CertifiedSpace(volume, CLEARANCE_M) if cert is None else cert
    path = cert.plan(start, goal, fixed_depth=fixed)
    valid_segments = all(cert.edge_free(a, b) for a,b in zip(path,path[1:]))
    if not valid_segments:
        raise ValueError('planner returned an uncertified segment')
    return dict(result='planned' if path else 'STOP',
                start_ned_m=tuple(start), goal_ned_m=tuple(goal),
                start_certified=cert.contains(start), goal_certified=cert.contains(goal),
                certified_voxels=int(cert.safe.sum()), path_ned_m=path,
                path_map_xyz_m=[(FLIP*p).tolist() for p in path],
                length_m=sum(math.dist(a,b) for a,b in zip(path,path[1:])) if path else None,
                all_segments_certified=valid_segments if path else False)


def decode(bag, out, decoder, log):
    parts = bag_parts(bag)
    msg, tick, count = last_map(parts)
    if msg is None:
        raise ValueError(f'no {OCTOMAP_3D_TOPIC} messages in the supplied bag')
    data = msg.data.tobytes()
    out.mkdir()
    leaves, native = out/'observed_leaves.csv', out/'native.ot'
    with TemporaryDirectory(prefix='native3d-plan-') as work:
        payload = Path(work)/'full.data'
        payload.write_bytes(data)
        result = subprocess.run([decoder,str(msg.resolution),payload,native,leaves],
                                stdout=subprocess.PIPE,stderr=log,text=True,check=True)
        check_native_file(native,data)
    vol = load_leaves(leaves, msg.resolution, msg.header.frame_id)
    vol.write(out/'planning_volume.npz','native observed leaf states; omitted cells stay unknown')
    return vol, dict(map_frame=msg.header.frame_id, resolution_m=msg.resolution, messages=count,
                     source_ns=tick, payload_sha256=sha256(data).hexdigest(),
                     native_payload_exact=True, native_counts=json.loads(result.stdout),
                     cells={name:int(np.count_nonzero(vol.voxels==state))
                            for name,state in (('free',FREE),('occupied',OCCUPIED),('unknown',UNKNOWN))})


def run_measured(bag, out, start_map_xyz, goal_map_xyz):
    out.mkdir()
    with (out/'run.log').open('x') as log, TemporaryDirectory(prefix='native3d-build-') as work:
        decoder = compile_decoder(Path(work),RUNTIME,log)
        volume, report = decode(bag,out/'native_map',decoder,log)
        start,goal = (FLIP*np.asarray(p,dtype=float) for p in (start_map_xyz,goal_map_xyz))
        cert = CertifiedSpace(volume, CLEARANCE_M)
        report.update(scope='recorded native map consumer, not SLAM precision or closed-loop navigation',
                      bag=str(bag), topic=OCTOMAP_3D_TOPIC, clearance_m=CLEARANCE_M,
                      fixed_depth=query(volume,start,goal,fixed=True,cert=cert)
                      if abs(start[2]-goal[2]) <= 1e-9 else None,
                      three_d=query(volume,start,goal,cert=cert), published_commands=False)
        print(json.dumps(report,indent=2,allow_nan=False),file=log)
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


def write_fixture_bag(volume, offset, writer, out, log):
    from array import array
    from octomap_msgs.msg import Octomap
    import rosbag2_py
    from rclpy.serialization import serialize_message

    native = out.with_suffix('.ot')
    keys = np.argwhere(volume.voxels!=UNKNOWN)
    centers = (volume.origin+(keys+.5)*volume.step+offset)*FLIP
    occupied = volume.voxels[tuple(keys.T)]==OCCUPIED
    rows = ''.join(f'{x:.8f} {y:.8f} {z:.8f} {int(v)}\n' for (x,y,z),v in zip(centers,occupied))
    counted = subprocess.run([writer,str(volume.step),native],input=rows,text=True,
                             stdout=subprocess.PIPE,stderr=log,check=True)
    counts = json.loads(counted.stdout)
    if counts['observed_occupied_leaves'] != occupied.sum() or counts['observed_free_leaves'] != (~occupied).sum():
        raise ValueError('fixture native map lost explicit voxel states')
    payload = native.read_bytes().partition(b'\ndata\n')[2]
    check_native_file(native,payload)
    msg = Octomap()
    msg.header.frame_id = 'stage3_map'
    msg.header.stamp.sec = 1
    msg.binary,msg.id,msg.resolution = False,'ColorOcTree',volume.step
    msg.data = array('b')
    msg.data.frombytes(payload)
    bag = rosbag2_py.SequentialWriter()
    bag.open(rosbag2_py.StorageOptions(uri=str(out),storage_id='sqlite3'),
             rosbag2_py.ConverterOptions('cdr','cdr'))
    bag.create_topic(rosbag2_py.TopicMetadata(name=OCTOMAP_3D_TOPIC,type='octomap_msgs/msg/Octomap',
                                             serialization_format='cdr'))
    bag.write(OCTOMAP_3D_TOPIC,serialize_message(msg),1_000_000_000)
    del bag
    native.unlink()


def run_fixture(out):
    from guarded_native_series import compile_writer
    from pipe_underpass import segment_to_segment
    from run_pipe_volume_demo import SCENE, make_fixture, mask_passage

    out.mkdir()
    snap = out/'config_snapshot'
    snap.mkdir()
    shutil.copy2(SCENE,snap/'pipe.json')
    scene = json.loads(SCENE.read_text())
    # Keep the verified synthetic fixture's 5 cm resolution. The narrower
    # clearance certificate has no continuous path at 10 cm in this fixture.
    step = .05
    offset = np.full(3,step/2)
    complete = make_fixture(scene,step)
    volumes = dict(complete=complete,unknown=mask_passage(complete,scene,'unknown'),
                   blocked=mask_passage(complete,scene,'blocked'))
    start,goal = (np.array(scene[k])+offset for k in ('start_ned_m','goal_ned_m'))
    reports = {}
    with (out/'run.log').open('x') as log, TemporaryDirectory(prefix='native3d-fixture-') as work:
        build = Path(work)
        writer,decoder = compile_writer(build),compile_decoder(build,RUNTIME,log)
        for label,volume in volumes.items():
            bag = out/f'{label}_native_bag'
            write_fixture_bag(volume,offset,writer,bag,log)
            imported,report = decode(bag,out/label,decoder,log)
            if (imported.voxels.shape!=volume.voxels.shape or not np.allclose(imported.origin,volume.origin+offset)
                    or not np.array_equal(imported.voxels,volume.voxels)):
                raise ValueError('fixture volume did not survive native map roundtrip')
            cert = CertifiedSpace(imported, CLEARANCE_M)
            report['fixture_grid_exact'] = True
            report['three_d'] = query(imported,start,goal,cert=cert)
            if label=='complete':
                report['fixed_depth'] = query(imported,start,goal,fixed=True,cert=cert)
            reports[label] = report
        p = reports['complete']['three_d']
        a,b = (np.array(scene['pipe'][k])+offset for k in ('axis_start_ned_m','axis_end_ned_m'))
        edges = list(zip(p['path_ned_m'],p['path_ned_m'][1:]))
        crossings = [u[2]+(v[2]-u[2])*(a[0]-u[0])/(v[0]-u[0]) for u,v in edges
                     if u[0]!=v[0] and min(u[0],v[0])<=a[0]<=max(u[0],v[0])]
        separation = min((segment_to_segment(u,v,a,b) for u,v in edges),default=0.)
        surface_gap = separation-scene['pipe']['radius_m']-scene['robot_radius_m']
        okay = (p['result']=='planned' and p['all_segments_certified']
                and math.dist(p['path_ned_m'][-1],goal)<=1e-9
                and crossings and min(crossings)>start[2] and surface_gap>=scene['margin_m']
                and reports['complete']['fixed_depth']['result']=='STOP'
                and reports['unknown']['three_d']['result']=='STOP'
                and reports['blocked']['three_d']['result']=='STOP')
        result = dict(scope='deterministic pipe fixture, not estimated observations or stage-four acceptance',
                      clearance_m=CLEARANCE_M, cases=reports, crossing_depth_m=min(crossings,default=None),
                      min_pipe_surface_gap_m=surface_gap, published_commands=False, passed=bool(okay))
        print(json.dumps(result,indent=2,allow_nan=False),file=log)
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    if not okay:
        raise ValueError('native pipe fixture failed its expected plan/STOP checks')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument('--derived',type=Path,help='SQLite bag containing stage3_map native ColorOcTree')
    src.add_argument('--fixture',action='store_true')
    p.add_argument('--start-map',nargs=3,type=float,help='goal and start use original stage3_map XYZ, Z up')
    p.add_argument('--goal-map',nargs=3,type=float)
    args = p.parse_args()
    if args.derived and (args.start_map is None or args.goal_map is None):
        p.error('measured map queries require two explicit stage3_map endpoints')
    if args.fixture and (args.start_map is not None or args.goal_map is not None):
        p.error('fixture uses its frozen endpoints')
    out = args.out.resolve()
    failed = out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        p.error('use a fresh evidence directory')
    try:
        result = (run_fixture(out) if args.fixture else
                  run_measured(args.derived.resolve(),out,args.start_map,args.goal_map))
    except Exception:
        if out.exists():
            out.rename(failed)
        raise
    print(json.dumps(result,indent=2,allow_nan=False))


if __name__=='__main__':
    main()
