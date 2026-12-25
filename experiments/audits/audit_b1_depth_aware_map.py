"""Score an offline native occupancy re-projection against the sealed fixture."""

import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import sys
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'stage4'))

from audit_flat_known_fixture import fixture_scene
from depth_aware_grid import (column_corners, contradicted_in_view, on_published_lattice,
                              project_depth_band, screen_unconfirmed_occupancy)
from flat_known_fixture import POST_NE
from local_mapping_odom import source_ns
from probe_live_bay_3d import RUNTIME, compile_decoder, decode_volume, stable_alignment
from volume_planner import FREE, OCCUPIED, UNKNOWN


FLIP = np.array((1., -1., -1.))
BODY_BAND_M = .43  # Same guarded half height as flat-planning handoff.
RING_M = .35       # Evaluation only, never used to build the candidate map.


def vector(v):
    return np.array([v.x, v.y, v.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def geometry(msg):
    h, w = msg.info.height, msg.info.width
    step, p, q = msg.info.resolution, msg.info.origin.position, msg.info.origin.orientation
    if (msg.header.frame_id != 'stage3_map' or not np.isclose(step, .1)
            or rotation(q).magnitude() > 1e-7 or len(msg.data) != w * h):
        raise ValueError('expected a sealed 0.10 m axis-aligned stage3_map occupancy grid')
    x, y = np.meshgrid(p.x + (np.arange(w) + .5) * step, p.y + (np.arange(h) + .5) * step)
    values = np.asarray(msg.data).reshape(h, w)
    if not np.isin(values, (-1, 0, 100)).all():
        raise ValueError('expected three-state native occupancy projection')
    return np.stack((x, -y), axis=-1), np.where(values == 100, OCCUPIED, values).astype(np.int8)


def metrics(grid, core, ring, original):
    occ, free, unknown = grid == OCCUPIED, grid == FREE, grid == UNKNOWN
    return dict(occupied=int(occ.sum()), free=int(free.sum()), unknown=int(unknown.sum()),
                core_cells=int(core.sum()), core_occupied=int((core & occ).sum()),
                core_blocked=int((core & ~free).sum()), ring_cells=int(ring.sum()),
                ring_occupied=int((ring & occ).sum()), ring_free=int((ring & free).sum()),
                ring_blocked=int((ring & ~free).sum()),
                original_unknown_to_free=int(((original == UNKNOWN) & free).sum()),
                original_occupied_to_unknown=int(((original == OCCUPIED) & unknown).sum()))


def run(folder, out, snapshot_count, stereo_keys=0, ray_evidence=False):
    from nav_msgs.msg import Odometry, OccupancyGrid
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    if not 2 <= snapshot_count <= 64:
        raise ValueError('use 2 to 64 source-timed snapshots')
    if stereo_keys and not 12 <= stereo_keys <= 100:
        raise ValueError('use 12 to 100 distinct source views for the stereo screen')
    if ray_evidence and not stereo_keys:
        raise ValueError('positive ray evidence requires the stereo source views')
    bag = folder / 'raw/raw_0.db3'
    if not bag.is_file() or not (bag.parent / 'metadata.yaml').is_file():
        raise ValueError('expected the restored sealed raw bag')
    _, radius, _, _ = fixture_scene(folder / 'config_snapshot/world.scn')  # Scoring only.
    with np.load(folder / 'stage3_observer/cloud_samples.npz', allow_pickle=False) as d:
        stamps = d['map_frames']['tick_ns'].astype(np.int64)
        capture_tick = int(stamps[-1]); begin, end = d['map_offset'][-2:]
        cloud = d['map_xyz'][begin:end].astype(float)
    pilot = [json.loads(s) for s in (folder / 'pilot.jsonl').read_text().splitlines()]
    begin = next(int(x['source_ns']) for x in pilot if x['event'] == 'task_started')
    stamps = stamps[(stamps >= begin) & (stamps <= capture_tick)]
    selections = set(map(int, stamps[np.linspace(0, len(stamps) - 1, min(snapshot_count, len(stamps))).astype(int)]))

    out.mkdir(parents=True, exist_ok=False)
    rows, rejected, comparison = [], {}, None
    with (out / 'run.log').open('x') as log, TemporaryDirectory(prefix='b1-depth-map-') as temp, closing(
        sqlite3.connect(bag.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
    ) as db:
        ids = dict(db.execute('SELECT name,id FROM topics'))

        def messages(topic, cls):
            return (deserialize_message(raw, cls) for raw, in db.execute(
                'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id', (ids[topic],)))

        def poses(topic):
            return {source_ns(m.header.stamp): m.pose.pose for m in messages(topic, Odometry)
                    if (m.header.frame_id, m.child_frame_id) == ('local_ned', 'bluerov2/base_link')}

        states = poses('/stage2/feedback/odometry')
        # Undo the routed pose's one-time yaw/XY zeroing only for evaluation.
        raw_pose = poses('/stage3/b1_fiducial/odometry')
        anchor = min(set(raw_pose) & set(states))
        a, b = raw_pose[anchor], states[anchor]
        yaw = rotation(b.orientation) * rotation(a.orientation).inv()
        shift = vector(b.position) - yaw.apply(vector(a.position))
        transforms = {
            source_ns(t.header.stamp): (rotation(t.transform.rotation), vector(t.transform.translation))
            for m in messages('/stage3/live_tf', TFMessage) for t in m.transforms
            if (t.header.frame_id, t.child_frame_id) == ('stage3_map', 'stage3_odom')
        }
        grids = {source_ns(m.header.stamp): m for m in messages('/stage3/map/octomap_grid', OccupancyGrid)
                 if source_ns(m.header.stamp) in selections}
        frames, view_cursor, stereo_counts = [], 0, None
        if stereo_keys:
            from collections import Counter

            import cv2

            from reconstruct_stereo_surface import read_poses, read_views, select_keys
            from replay_incremental_surface import IncrementalSurface

            cv2.setNumThreads(4)
            admitted = read_poses(db)
            keys = [t for t in select_keys(admitted) if min(selections) <= t <= capture_tick]
            indices = np.linspace(0, len(keys) - 1, min(stereo_keys, len(keys))).astype(int)
            stereo_counts = Counter()
            frames, baseline = read_views(db, {keys[i]: admitted[keys[i]] for i in indices},
                                          folder / 'config_snapshot/robot.scn', stereo_counts)
            if len(frames) < 12 or any(f.depth.shape != (720, 1280) for f in frames):
                raise ValueError('expected at least 12 source-matched 720p calibrated stereo views')
            stereo_counts.update(matched_720p_pairs=len(frames))
            surface = IncrementalSurface(baseline)
            print(json.dumps(dict(stereo_input=stereo_counts)), file=log, flush=True)
        decoder = compile_decoder(Path(temp), RUNTIME, log)
        for native in messages('/stage3/map/octomap_full', Octomap):
            stamp = source_ns(native.header.stamp)
            if stamp not in selections:
                continue
            alignment = stable_alignment(transforms, stamp)
            if stamp not in grids or stamp not in states or alignment is None:
                rejected[stamp] = dict(exact_grid=stamp in grids, exact_pose=stamp in states,
                                       stable_tf=alignment is not None)
                continue
            if (native.id, native.binary, native.header.frame_id) != ('ColorOcTree', False, 'stage3_map'):
                raise ValueError('expected exact native full ColorOcTree')
            volume = decode_volume(decoder, native, binary=True)
            r, translation, _ = alignment
            origin = FLIP * (r.apply(FLIP * vector(states[stamp].position)) + translation)
            normal = FLIP * r.apply((0., 0., 1.))
            before, original = geometry(grids[stamp])
            if not np.isclose(volume.step, grids[stamp].info.resolution):
                raise ValueError('raw OctoMap and published occupancy require the same resolution')
            args = (volume, origin, normal, BODY_BAND_M)
            slab = on_published_lattice(project_depth_band(*args), volume.origin, before, volume.step, original)
            structural = on_published_lattice(project_depth_band(*args, corroborate=True),
                                              volume.origin, before, volume.step, original)
            assert np.array_equal(slab == FREE, structural == FREE)
            assert not (((slab == FREE) | (structural == FREE)) & (original == UNKNOWN)).any()

            def geographical(points):
                local = FLIP * r.inv().apply(FLIP * points.reshape(-1, 3) - translation)
                return yaw.inv().apply(local - shift).reshape(points.shape)

            z = origin[2] - (before - origin[:2]) @ normal[:2] / normal[2]
            truth_coords = geographical(np.dstack((before, z)))
            dist = np.linalg.norm(truth_coords[..., :2] - POST_NE, axis=-1)
            core, ring = dist <= radius, (dist > radius) & (dist <= RING_M)
            score = dict(stamp_ns=stamp, payload_sha256=sha256(native.data.tobytes()).hexdigest(),
                         depth_m=float(states[stamp].position.z), grid_shape=original.shape,
                         raw=metrics(original, core, ring, original),
                         depth_band=metrics(slab, core, ring, original),
                         structural_band=metrics(structural, core, ring, original))
            if frames:
                while view_cursor < len(frames) and frames[view_cursor].tick <= stamp:
                    surface.add(frames[view_cursor])
                    view_cursor += 1

                def inside_band(points):
                    points = FLIP * (r.apply(points) + translation)
                    return points[np.abs((points - origin) @ normal) <= BODY_BAND_M]

                observed, confirmed = np.empty((0, 3)), np.empty((0, 3))
                if surface.views:
                    observed = inside_band(np.concatenate([v.xyz for v in surface.views]))
                    confirmed = inside_band(np.concatenate([v.xyz[v.first_confirmation > 0]
                                                            for v in surface.views]))
                screened = screen_unconfirmed_occupancy(original, before, observed[:, :2],
                                                         confirmed[:, :2], volume.step)
                assert np.array_equal(screened == FREE, original == FREE)
                score['repeat_view_screen'] = (metrics(screened, core, ring, original) |
                    dict(input_views=view_cursor, observed_band_samples=len(observed),
                         confirmed_band_samples=len(confirmed)))
                if ray_evidence:
                    from reconstruct_stereo_surface import witness_pair_support

                    occupied = original == OCCUPIED
                    corners = column_corners(before[occupied], volume.step, origin, normal, BODY_BAND_M)
                    local = r.inv().apply(FLIP * corners.reshape(-1, 3) - translation)
                    witnesses = []
                    for view in frames[:view_cursor]:
                        optical = view.rotation.inv().apply(local - view.center).reshape(corners.shape)
                        vote = contradicted_in_view(optical, view.k, view.depth, baseline)
                        if vote.any():
                            witnesses.append((view, vote))
                    witnessed = witness_pair_support(local.reshape(corners.shape).mean(axis=1), witnesses)
                    contradicted = original.copy()
                    contradicted[tuple(np.argwhere(occupied)[witnessed].T)] = UNKNOWN
                    assert np.array_equal(contradicted == FREE, original == FREE)
                    score['positive_ray_screen'] = (
                        metrics(contradicted, core, ring, original) |
                        dict(witness_views=len(witnesses), contradicted_cells=int(witnessed.sum())))
            rows.append(score)
            print(json.dumps(score, ensure_ascii=False), file=log, flush=True)
            if stamp == capture_tick:
                point_ned = cloud * FLIP
                geo = geographical(point_ned)
                near = np.linalg.norm(geo[:, :2] - POST_NE, axis=-1) <= .30
                within = np.abs((point_ned - origin) @ normal) <= BODY_BAND_M
                score['points'] = dict(total=len(cloud), near_pillar=int(near.sum()),
                    near_pillar_inside_body_band=int((near & within).sum()),
                    observed_depth_span_m=([float(geo[near, 2].min()), float(geo[near, 2].max())] if near.any() else None),
                    scope='existing points only; body band changes the projection, not the 3D reconstruction')
                comparison = dict(raw=original, depth_band=slab, structural_band=structural,
                                  xy=truth_coords[..., :2], pillar_center=np.asarray(POST_NE), pillar_radius=radius,
                                  cloud=geo, cloud_inside_body_band=within)
                if frames:
                    comparison.update(repeat_view_screen=screened,
                                      stereo_observed=geographical(observed),
                                      stereo_confirmed=geographical(confirmed))
                if ray_evidence:
                    comparison.update(positive_ray_screen=contradicted)

    if comparison is None or len(rows) < 2:
        raise ValueError('the previously reported #08 epoch and multiple time-matched frames are required')
    np.savez_compressed(out / 'paired-grids.npz', **comparison)
    report = dict(source=str(folder), scope='offline A/B only, no published commands or mapping inputs from truth',
                  unchanged_resolution_m=.10, half_height_m=BODY_BAND_M,
                  rejected=rejected, requested_snapshots=len(selections), paired_snapshots=len(rows),
                  stereo_input=(dict(stereo_counts) if stereo_counts is not None else None),
                  same_epoch_as_reported_snapshot=next(r for r in rows if r['stamp_ns'] == capture_tick),
                  per_snapshot=rows)
    (out / 'summary.json').write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'per_snapshot'}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--snapshots', type=int, default=20)
    parser.add_argument('--stereo-keys', type=int, default=0)
    parser.add_argument('--ray-evidence', action='store_true')
    a = parser.parse_args()
    run(a.source, a.out, a.snapshots, a.stereo_keys, a.ray_evidence)
