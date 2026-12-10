"""Compare observed route reuse with fresh search on identical, sealed bay inputs."""
import argparse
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


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args = parser.parse_args()
    run = args.run
    summary = json.loads((run/'summary.json').read_text())
    if not (run/'raw/metadata.yaml').is_file() or summary['process_exit'].get('bag')!=0:
        parser.error('expected a sealed recorder')
    with TemporaryDirectory(prefix='b0-replan-audit-') as tmp, (Path(tmp)/'build.log').open('x') as log:
        decoder = compile_decoder(Path(tmp),RUNTIME,log)
        print(json.dumps(audit(run,decoder),indent=2,allow_nan=False))
