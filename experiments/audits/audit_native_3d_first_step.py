"""Audit a short, fully observed 3D swept capsule without altering native map cells."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from audit_latest_bay_maps import replay_rows
from probe_live_bay_3d import ENDPOINTS, decode_volume, stable_alignment
from project_guarded_native_b0 import RUNTIME, compile_decoder
from run_native_3d_plan import CLEARANCE_M, FLIP, query
from volume_planner import CertifiedSpace, FREE, OCCUPIED, UNKNOWN


def capsule_counts(volume, start, goal, radius=CLEARANCE_M):
    """Bound cube/swept-sphere intersection using each cube's enclosing sphere.

    Counts can overestimate blockers, but do not miss an intersected cube.
    The entire old and new envelope is tested, including rear/side unknowns.
    """
    a, b = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    if (a.shape != (3,) or b.shape != (3,) or not np.isfinite([a, b]).all()
            or not math.isfinite(radius) or radius <= 0.):
        raise ValueError('expected finite NED endpoints and positive radius')
    lower, upper = volume.origin, volume.origin + volume.step*np.asarray(volume.voxels.shape)
    low, high = np.minimum(a, b)-radius, np.maximum(a, b)+radius
    border = bool(np.any(low <= lower+1e-10) or np.any(high >= upper-1e-10))
    shape = np.array(volume.voxels.shape)
    i0 = np.clip(np.floor((low-lower)/volume.step)-1, 0, shape).astype(int)
    i1 = np.clip(np.floor((high-lower)/volume.step)+2, 0, shape).astype(int)
    view = volume.voxels[tuple(slice(i, j) for i, j in zip(i0, i1))]
    idx = np.argwhere(view != FREE)
    points = lower+(idx+i0+.5)*volume.step
    offset = points-a
    travel = b-a
    length_squared = travel@travel
    if length_squared:
        closest = np.clip(offset@travel/length_squared, 0., 1.)
        offset -= closest[:, None]*travel
    possible_hit = np.einsum('ij,ij->i', offset, offset) <= (radius+.5*math.sqrt(3)*volume.step+1e-10)**2
    values = view[tuple(idx[possible_hit].T)]
    return dict(border=border, occupied=int(np.count_nonzero(values == OCCUPIED)),
                unknown=int(np.count_nonzero(values == UNKNOWN)))


def clear(counts):
    return not counts['border'] and not counts['occupied'] and not counts['unknown']


def candidates(current, goal):
    horizontal = np.asarray(goal[:2])-current[:2]
    norm = np.linalg.norm(horizontal)
    if norm <= 1e-10:
        return
    n, e = horizontal/norm
    for angle in (0., -20., 20.):
        c, s = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
        for dn in (0., .04, -.04):
            end = np.asarray(current)+[.15*(c*n-s*e), .15*(s*n+c*e), dn]
            if np.linalg.norm(end-goal) < np.linalg.norm(np.asarray(current)-goal):
                yield end


def examine(source, failed_audit, decoder, *, join_certified=False):
    pairs = {row['source_stamp_ns']: row for row in failed_audit['rows']
             if row['reason'] == 'start_uncertified'}
    maps, transforms, _ = replay_rows(source/'raw')
    rows = []
    for stamp, message in maps:
        if stamp not in pairs:
            continue
        alignment = stable_alignment(transforms, stamp)
        if alignment is None:
            raise ValueError('paired TF did not reproduce')
        rotation, trans, _ = alignment
        to_map = lambda p: FLIP*(rotation.apply(FLIP*np.asarray(p))+trans)
        actual = pairs.pop(stamp)
        start = to_map(actual['start_ned_m'])
        vol = decode_volume(decoder, message, binary=True)
        stationary = capsule_counts(vol, start, start)
        directions = []
        if clear(stationary):
            for end in candidates(actual['start_ned_m'], np.asarray(ENDPOINTS[1])):
                blocked = capsule_counts(vol, start, to_map(end))
                directions.append(dict(end_ned_m=end.tolist(), blocked=blocked, clear=clear(blocked)))
        continuation = None
        if join_certified and any(i['clear'] for i in directions):
            strict = CertifiedSpace(vol, CLEARANCE_M)
            goal = to_map(ENDPOINTS[1])
            for step in directions:
                end = to_map(step['end_ned_m'])
                if not step['clear'] or not strict.contains(end):
                    continue
                route = query(vol, end, goal, cert=strict)
                if route['all_segments_certified']:
                    continuation = dict(entry=step['end_ned_m'], after_entry=route)
                    break
        rows.append(dict(source_stamp_ns=stamp, pose_source_ns=actual['pose_source_ns'],
                         stationary=stationary, directions=directions,
                         any_forward_capsule_clear=any(i['clear'] for i in directions),
                         continuation=continuation))
    if pairs or not rows:
        raise ValueError('paired audited maps missing')
    return {'scope': 'offline geometry only; no commands, reclassification, braking proof, or live navigation release',
            'clearance_m': CLEARANCE_M, 'advance_m': .15, 'snapshots':len(rows),
            'with_clear_stationary_capsule': sum(clear(row['stationary']) for row in rows),
            'with_any_clear_forward_capsule': sum(row['any_forward_capsule_clear'] for row in rows),
            'join_certified_evaluated': join_certified,
            'with_certified_continuation_to_goal': sum(row['continuation'] is not None for row in rows) if join_certified else None,
            'remaining_start_blockers': dict(Counter(
                label for row in rows for label in ('occupied','unknown','border')
                if row['stationary'][label])),
            'rows': rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('failed_audit', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--join-certified-route', action='store_true',
                        help='try the unchanged strict 3D planner from verified forward step endpoints')
    args = parser.parse_args()
    with TemporaryDirectory(prefix='native-3d-first-step-') as temp:
        with (Path(temp)/'build.log').open('x') as log:
            decoder = compile_decoder(Path(temp), RUNTIME, log)
            result = examine(args.source, json.loads(args.failed_audit.read_text()), decoder,
                             join_certified=args.join_certified_route)
    with args.output.open('x') as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write('\n')


if __name__ == '__main__':
    main()
