"""Compare observed route reuse with fresh search on identical, sealed bay inputs."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from audit_latest_bay_maps import replay_rows
from probe_live_bay_3d import ENDPOINTS, decode_volume, drop_start_voxel_center, stable_alignment
from run_native_3d_plan import CLEARANCE_M, FLIP, CertifiedSpace, query
from project_guarded_native_b0 import RUNTIME, compile_decoder
from online_bay_tracking import follow_target
from volume_planner import OCCUPIED, UNKNOWN


def audit(run, decoder):
    pilot = [json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines()]
    if any(row['feedback_source'] != 'svin2' for row in pilot):
        raise ValueError('expected estimated feedback')
    handoff = next(row['source_ns'] for row in pilot if row['event'] == 'task_finished')
    samples = {}
    for row in pilot:
        if row['event'] == 'live_bay_tracking_sample':
            samples.setdefault(row['map_source_ns'], row)
    maps, transforms, _ = replay_rows(run/'raw')
    goal = ENDPOINTS[1]
    rows = []
    for stamp, message in maps:
        if stamp not in samples:
            continue
        aligned = stable_alignment(transforms, stamp)
        if aligned is None:
            continue
        sample = samples[stamp]
        pose, old = sample['actual_ned_m'], sample['target_ned_m']
        rotation, trans, _ = aligned
        world = lambda p: FLIP*(rotation.apply(FLIP*np.asarray(p))+trans)
        local = lambda p: tuple(FLIP*rotation.inv().apply(FLIP*np.asarray(p)-trans))
        volume = decode_volume(decoder,message,binary=True)
        cert = CertifiedSpace(volume,CLEARANCE_M)
        planned = query(volume,world(pose),world(goal),cert=cert)
        path = drop_start_voxel_center(planned['path_ned_m'],cert)
        route = [pose, *(local(p) for p in path[1:])] if path else []
        edge = lambda a,b: cert.edge_free(world(a),world(b))
        target = follow_target(pose,route,edge) if route else None
        if target is not None and not edge(pose,target):
            raise ValueError('candidate returned an uncertified direction')
        progress = lambda p: math.dist(pose,goal)-math.dist(p,goal)
        rows.append(dict(task_time_after_handoff_s=(sample['source_ns']-handoff)/1e9,
                         native_map_source_ns=stamp, routed_pose_source_ns=sample['source_pose_ns'],
                         position_m=pose, fresh_certified_route=route,
                         observed_target=old, fresh_target=target,
                         observed_goal_progress_m=progress(old),
                         fresh_goal_progress_m=progress(target) if target is not None else None))
    if not rows:
        raise ValueError('found no recorded tracking samples on exact native maps')
    return dict(scope='same sealed poses and maps, one observed sample per map, no truth or motion replay',
                clearance_m=CLEARANCE_M, progress_diagnostic_threshold_m=.03,
                comparable_rows=len(rows),
                observed_goal_progress_over_3cm=sum(x['observed_goal_progress_m']>.03 for x in rows),
                fresh_goal_progress_over_3cm=sum((x['fresh_goal_progress_m'] or 0.)>.03 for x in rows),
                fresh_no_certified_target=sum(x['fresh_target'] is None for x in rows), rows=rows)


def blocker_types(volume, point, travel_axis=None):
    # Match CertifiedSpace's center-distance bound and padded-unknown border.
    limit = CLEARANCE_M+math.sqrt(3)*volume.step
    index = np.asarray(volume.index(point))
    cells = math.ceil(limit/volume.step)
    lo = np.maximum(0,index-cells)
    hi = np.minimum(np.asarray(volume.voxels.shape),index+cells+1)
    if np.any(hi<=lo):
        return {'unknown':0,'occupied':0,'border':True}
    block = volume.voxels[tuple(slice(a,b) for a,b in zip(lo,hi))]
    coordinates = np.indices(block.shape).transpose(1,2,3,0)+lo-index
    ball = ((coordinates**2).sum(axis=-1)*volume.step**2)<=limit**2
    outside = np.minimum(index+1,np.asarray(volume.voxels.shape)-index)
    unknown=ball & (block==UNKNOWN)
    result=dict(unknown=int(np.count_nonzero(unknown)),
                occupied=int(np.count_nonzero(ball & (block==OCCUPIED))),
                border=bool(np.any(outside*volume.step<=limit)))
    if travel_axis is not None and np.linalg.norm(travel_axis)>1e-8:
        center=np.asarray(volume.center(index))
        offsets=center+coordinates[unknown]*volume.step-point
        longitudinal=offsets@(travel_axis/np.linalg.norm(travel_axis))
        front=int(np.count_nonzero(longitudinal>=.05))
        rear=int(np.count_nonzero(longitudinal<=-.05))
        result['unknown_along_goal_axis']=dict(front=front,rear=rear,side=result['unknown']-front-rear)
    return result


def failures(run, decoder):
    jobs, misses = {}, {}
    for line in (run/'live_3d_actual_start.jsonl').read_text().splitlines():
        row = json.loads(line)
        stamp = row.get('source_stamp_ns')
        if row['kind'] == 'tracking_job_dispatched':
            jobs[stamp] = row
        if row['kind'] == 'tracking_job_completed' and row.get('path_points') == 0 and stamp in jobs:
            misses[stamp] = jobs[stamp]
    maps, transforms, _ = replay_rows(run/'raw')
    rows = []
    for stamp, message in maps:
        if stamp not in misses:
            continue
        aligned = stable_alignment(transforms,stamp)
        if aligned is None:
            continue
        rotation, trans, _ = aligned
        world = lambda p: FLIP*(rotation.apply(FLIP*np.asarray(p))+trans)
        volume = decode_volume(decoder,message,binary=True)
        cert = CertifiedSpace(volume,CLEARANCE_M)
        job = misses[stamp]
        start, goal = world(job['start_ned_m']),world(ENDPOINTS[1])
        planar_goal=world((*ENDPOINTS[1][:2],job['start_ned_m'][2]))
        planned = query(volume,start,goal,cert=cert)
        start_ok, goal_ok = planned['start_certified'],planned['goal_certified']
        reason = ('both_endpoints' if not start_ok and not goal_ok else
                  'start_uncertified' if not start_ok else 'goal_uncertified' if not goal_ok else
                  'disconnected' if not planned['path_ned_m'] else 'route_found_offline')
        rows.append(dict(source_stamp_ns=stamp, pose_source_ns=job['pose_source_ns'],
                         start_ned_m=job['start_ned_m'], reason=reason,
                         start_blocking_voxels=blocker_types(volume,start,planar_goal-start) if not start_ok else None,
                         goal_blocking_voxels=blocker_types(volume,goal) if not goal_ok else None))
    if not rows:
        raise ValueError('no logged failed jobs have matching native map and TF')
    return dict(scope='no truth; exact recorded native map, admitted start and stable TF',
                goal_axis_side_band_m=.05,
                failure_per_native_stamp=dict(Counter(row['reason'] for row in rows)),rows=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--failure-certificates',action='store_true',
                        help='identify which endpoints lost the native clearance certificate')
    args = parser.parse_args()
    run = args.run
    summary = json.loads((run/'summary.json').read_text())
    if not (run/'raw/metadata.yaml').is_file() or summary['process_exit'].get('bag')!=0:
        parser.error('expected a sealed recorder')
    with TemporaryDirectory(prefix='b0-replan-audit-') as tmp, (Path(tmp)/'build.log').open('x') as log:
        decoder = compile_decoder(Path(tmp),RUNTIME,log)
        inspect = failures if args.failure_certificates else audit
        print(json.dumps(inspect(run,decoder),indent=2,allow_nan=False))
