"""Compare a fixed depth query with a 3D query on measured cross-pipe OctoMap."""

import argparse
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from scipy.ndimage import distance_transform_edt

from project_guarded_native_b0 import ODOM, RUNTIME, native_frames
from pipe_view_coverage import ALTERNATE_GOAL_NED, PIPE_PROBES_NED

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'stage4'))
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN, Volume


def local_volume(cells, occupied, resolution):
    # FLU indices are cell corners, so reversing Y and Z needs -1.
    indices = cells * (1,-1,-1) + (0,-1,-1)
    lo, hi = indices.min(axis=0), indices.max(axis=0)
    shape = tuple(hi-lo+1)
    if math.prod(shape) > 8_000_000:
        raise ValueError('native local planning volume is oversized')
    values = np.full(shape, UNKNOWN, dtype=np.int8)
    values[tuple((indices-lo).T)] = np.where(occupied, OCCUPIED, FREE)
    return Volume(values, lo*resolution, resolution, 'local_ned')


def state(volume, point):
    i = volume.index(point)
    if any(k < 0 or k >= n for k,n in zip(i, volume.voxels.shape)):
        return 'outside'
    return {UNKNOWN:'unknown', FREE:'free', OCCUPIED:'occupied'}[volume.voxels[i]]


def coverage(volume, points):
    """Measure why a route failed without changing the candidate map."""
    cells = volume.voxels
    distance = lambda mask: distance_transform_edt(np.pad(mask,1),sampling=volume.step)[1:-1,1:-1,1:-1]
    slack = math.sqrt(3.)*volume.step
    available = np.maximum(0.,distance(cells==FREE)-slack)
    # Diagnostic upper bound, never supplied to the planner.
    observed = np.maximum(0.,distance(cells!=UNKNOWN)-slack)
    indices = [volume.index(p) for p in points]
    def at(field,i):
        return float(field[i]) if all(0<=k<n for k,n in zip(i,cells.shape)) else 0.
    return dict(max_clearance_m=float(available.max()), max_if_only_unknown_blocked_m=float(observed.max()),
                endpoints=[dict(point_ned_m=tuple(p), state=state(volume,p), clearance_m=at(available,i),
                                clearance_if_only_unknown_blocked_m=at(observed,i))
                           for p,i in zip(points,indices)])


def assess(native, out, *, station_goal=False):
    summary = json.loads((native.parent/'summary.json').read_text())
    manifest = json.loads((native/'summary.json').read_text())
    if (summary['feedback'] != 'svin2' or not Path(summary['source']).name.startswith('B0_svin2_cross_pipe_survey_')
            or manifest['frame'] != ODOM or not manifest['rosbag_readback_exact']):
        raise ValueError('expected verified estimate-only guarded pipe fixture data')
    out.mkdir()
    with TemporaryDirectory(prefix='pipe-native-') as folder, (out/'run.log').open('x') as log:
        for tick, resolution, cells, occupied in native_frames(native, manifest, Path(folder), RUNTIME, log):
            pass
        vol = local_volume(cells, occupied, resolution)
        vol.write(out/'native_pipe_volume.npz', 'estimated guarded native ColorOcTree, no truth input')
        cert = CertifiedSpace(vol, .55)
        start,goal = (PIPE_PROBES_NED[k] for k in ('upper_start','upper_goal'))
        lower_start,lower_goal = (PIPE_PROBES_NED[k] for k in ('lower_start','lower_goal'))
        probes = {'same_depth_baseline': (start, goal, True), 'cross_pipe_3d': (start, goal, False),
                  'same_depth_under_pipe': (lower_start, lower_goal, True)}
        if station_goal:
            probes.update(station_goal_same_depth=(start, ALTERNATE_GOAL_NED, True),
                          station_goal_3d=(start, ALTERNATE_GOAL_NED, False))
        tests = {}
        for key,(a,b,fixed) in probes.items():
            route = cert.plan(a,b,fixed_depth=fixed)
            tests[key] = dict(start_ned=a, goal_ned=b, start_state=state(vol,a), goal_state=state(vol,b),
                              start_certified=cert.contains(a), goal_certified=cert.contains(b),
                              result='route' if route else 'STOP', route_ned_m=route)
        report = dict(scope='shadow isolated pipe fixture, not production planner and no actuation',
                      feedback_source='svin2', truth_used=False, source_tick_ns=tick,
                      source_completed=summary.get('source_completed', False),
                      terminated_prefix_cutoff_ns=summary.get('terminated_prefix_cutoff_ns'),
                      native_messages=manifest['messages'], clearance_m=.55, resolution_m=resolution,
                      states={name:int(np.count_nonzero(vol.voxels==i)) for name,i in
                              (('occupied',OCCUPIED),('free',FREE),('unknown',UNKNOWN))},
                      certified_free_voxels=int(cert.safe.sum()), tests=tests,
                      coverage=coverage(vol,(*PIPE_PROBES_NED.values(), ALTERNATE_GOAL_NED)
                                        if station_goal else PIPE_PROBES_NED.values()))
        (out/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), file=log)
    return report


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('native', type=lambda path: Path(path).resolve())
    cli.add_argument('output', type=lambda path: Path(path).resolve())
    cli.add_argument('--station-goal', action='store_true', help='also query the separate short-station target')
    args = cli.parse_args()
    failed = args.output.with_name(args.output.name+'_failed')
    if args.output.exists() or failed.exists():
        cli.error('use a fresh evidence directory')
    try:
        print(json.dumps(assess(args.native,args.output,station_goal=args.station_goal), indent=2))
    except Exception:
        if args.output.exists():
            args.output.rename(failed)
        raise
