"""Offline T2 measured 2D mosaic and cross-window repeatability, with no truth input."""

import argparse
from collections import Counter
from dataclasses import dataclass
from itertools import combinations
import csv
import importlib
import json
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
STATUS = '/stage2/feedback/status'
ODOM = '/stage2/feedback/odometry'
NS = 10**9
AXES = [0, 1, 5]
# T2 8 Hz nominal, rounded to 130 ms on the 10 ms source-clock grid with one
# additional physics tick of phase tolerance. Still below a missed sample.
MAX_GAP_NS = 140_000_000
NORMAL_AGREEMENT = .70  # Same unoriented normal agreement as register_msis.direction.


@dataclass(frozen=True)
class Pose:
    stamp: int
    segment: int
    xy: tuple
    yaw: float
    covariance: np.ndarray


class AnchorTimeline:
    def __init__(self, poses, invalid):
        self.poses = sorted(poses, key=lambda p: p.stamp)
        self.stamps = np.array([p.stamp for p in self.poses], dtype=np.int64)
        if len(self.stamps) < 2 or np.any(np.diff(self.stamps) <= 0):
            raise ValueError('need distinct admitted horizontal poses')
        self.invalid = invalid

    def invalid_between(self, lo, hi):
        return any(a <= hi and (b is None or b > lo) for a, b in self.invalid)

    def at(self, stamp):
        if self.invalid_between(stamp, stamp):
            return None, 'invalid_feedback_interval'
        j = int(np.searchsorted(self.stamps, stamp))
        if j < len(self.stamps) and self.stamps[j] == stamp:
            return self.poses[j], 'exact'
        if j == 0 or j == len(self.stamps):
            return None, 'no_bracket'
        a, b = self.poses[j-1:j+1]
        if a.segment != b.segment or self.invalid_between(a.stamp, b.stamp):
            return None, 'crosses_invalid_feedback_segment'
        if b.stamp - a.stamp > MAX_GAP_NS:
            return None, 'bracket_too_wide'
        u = (stamp - a.stamp) / (b.stamp - a.stamp)
        xy = tuple((1-u)*np.asarray(a.xy) + u*np.asarray(b.xy))
        yaw = a.yaw + u*math.remainder(b.yaw - a.yaw, 2*math.pi)
        # Mixture of the endpoint covariance diagnostics, not a fused estimate.
        return Pose(stamp, a.segment, xy, yaw, (1-u)*a.covariance + u*b.covariance), 'interpolated'


def source_ns(stamp):
    return stamp.sec*NS + stamp.nanosec


def read_topic(db, topic, msg):
    from rclpy.serialization import deserialize_message

    sql = 'SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) ORDER BY id'
    return [deserialize_message(buf, msg) for (buf,) in db.execute(sql, (topic,))]


def admitted_planar(state):
    return (state.get('feedback_source') == 'svin2' and state.get('truth_comparison') is False
            and state.get('time_status') == 'valid' and state.get('horizontal_valid') is True
            and state.get('horizontal_axes_only') is True and state.get('full_state_valid') is False
            and state.get('pose_valid_axes') == AXES)


def read_timeline(db):
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    admitted, invalid = {}, []
    previous_clock, segment, bad_since, epoch = -1, 0, 0, None
    for msg in read_topic(db, STATUS, String):
        row = json.loads(msg.data)
        if row.get('feedback_source') != 'svin2' or row.get('truth_comparison') is not False:
            raise ValueError('unexpected feedback source in T2 source bag')
        clock = row['source_clock_ns']
        clock_map = row.get('clock_map_id')
        if clock < previous_clock or (clock_map and epoch not in (None, clock_map)):
            raise ValueError('one local mosaic cannot span clock-map epochs or clock regressions')
        epoch = epoch or clock_map
        previous_clock = clock
        if clock_map and admitted_planar(row):
            if bad_since is not None:
                invalid.append((bad_since, clock))
                segment += 1
                bad_since = None
            if row.get('odometry_published') is True:
                stamp = row['source_ns']
                if not (0 < stamp <= clock) or stamp in admitted:
                    raise ValueError('invalid admitted odometry stamp')
                admitted[stamp] = segment
        elif bad_since is None:
            bad_since = clock
    if bad_since is not None:
        invalid.append((bad_since, None))

    poses = []
    for m in read_topic(db, ODOM, Odometry):
        stamp = source_ns(m.header.stamp)
        if stamp not in admitted:
            continue
        if (m.header.frame_id, m.child_frame_id) != ('local_ned', 'bluerov2/base_link'):
            raise ValueError('unexpected horizontal frame')
        p, q = m.pose.pose.position, m.pose.pose.orientation
        c = np.asarray(m.pose.covariance).reshape(6, 6)[np.ix_(AXES, AXES)]
        if (not np.isfinite([p.x, p.y, q.x, q.y, q.z, q.w]).all() or not np.isfinite(c).all()
                or not np.allclose(c, c.T) or np.linalg.eigvalsh(c)[0] <= 0):
            raise ValueError('invalid admitted horizontal pose or covariance')
        yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        poses.append(Pose(stamp, admitted[stamp], (p.x, p.y), yaw, c))
    return AnchorTimeline(poses, invalid), epoch


def mutual_matches(xy_a, normals_a, xy_b, normals_b, distance):
    if not len(xy_a) or not len(xy_b):
        return np.array([], dtype=int), np.array([], dtype=int), np.array([])
    d, j = cKDTree(xy_b).query(xy_a)
    i = np.arange(len(xy_a))
    back = cKDTree(xy_a).query(xy_b)[1]
    dot = np.abs(np.sum(normals_a * normals_b[j], axis=1))
    keep = (back[j] == i) & (d <= distance) & (dot >= NORMAL_AGREEMENT)
    return i[keep], j[keep], d[keep]


def place_cloud(xy, normals, pose):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    rot = np.array([[c, -s], [s, c]])
    offset = xy @ rot.T
    # First-order propagation of anchor XY/yaw only. Excludes uncertainty
    # of sonar point selection, scan fit, correlations and absolute drift.
    jac = np.repeat(np.eye(2, 3)[None, :, :], len(xy), axis=0)
    jac[:, :, 2] = np.column_stack((-offset[:, 1], offset[:, 0]))
    variance = jac @ pose.covariance @ jac.transpose(0, 2, 1)
    return offset + pose.xy, normals @ rot.T, np.sqrt(np.linalg.eigvalsh(variance)[:, -1])


def pair_geometry(solver, raw, imu, lever, basis, packet):
    fit, old = solver.fit, solver.old
    legs = [[beam for beam in raw if p['used_start_ns'] <= beam['stamp_ns'] <= p['used_end_ns']]
            for p in packet['projections']]
    common, bins = fit.common.common_beams(*legs, old.tick(imu[0].header.stamp), old.tick(imu[-1].header.stamp))
    if len(bins) != packet['common_bins']:
        raise ValueError('frozen replay matching native angles changed')
    anchors = [packet['reference_ns'], packet['moving_ns']]
    geom, yaw, _ = fit.joint_beam_geometry(common, anchors, imu, lever, basis)
    if not np.isclose(yaw, packet['T_reference_moving']['yaw_rad'], rtol=0., atol=1e-7):
        raise ValueError('frozen replay measured rotation changed')
    clouds = fit.clouds(geom, np.asarray(packet['local_reference_velocity_mps']),
                       lambda indices: np.ones(len(indices), dtype=bool),
                       lambda xy, ids: solver.FastSurfels(xy, ids, old.POLICY['surfel']))
    points = np.vstack([c.points for c, _ in clouds])
    normals = np.vstack([c.normals for c, _ in clouds])
    held = np.concatenate([fit.held_mask(c.indices) for c, _ in clouds])
    return points, normals, held, [len(c.points) for c, _ in clouds]


def read_packets(replay, source, begin, end):
    cmd = json.loads((replay/'command.json').read_text())['player']
    integrity = json.loads((replay/'summary.json').read_text())
    if (integrity.get('passed') is not True or cmd[:3] != ['ros2', 'bag', 'play']
            or Path(cmd[3]).resolve() != (source/'raw').resolve()
            or set(cmd[cmd.index('--topics')+1:]) != {
                '/clock', '/bluerov2/imu', '/bluerov2/msis/last_beam', '/bluerov2/pressure'
            }):
        raise ValueError('expected successful sensor-only replay of this capture')
    records = [json.loads(s) for s in (replay/'frontend.jsonl').read_text().splitlines()]
    packets = [r for r in records if r['event'] == 'published']
    if [r['wire'] for r in packets] != (replay/'observed-packets.txt').read_text().splitlines():
        raise ValueError('replay output ROS delivery differs from frontend log')
    previous = 0
    for r in packets:
        if not (previous < r['support_first_ns'] <= r['reference_ns'] < r['moving_ns']
                <= r['support_last_ns'] <= r['available_ns'] <= r['decision_clock_ns']):
            raise ValueError('replay support must be disjoint and causal')
        previous = r['support_last_ns']
    return [r for r in packets if begin <= r['reference_ns'] < r['moving_ns'] <= end]


def repeat_evidence(groups, distance):
    repeat = [np.ones(len(g[1]), dtype=int) for g in groups]
    held_repeat = [np.zeros(len(g[1]), dtype=int) for g in groups]
    checks = []
    for a, b in combinations(range(len(groups)), 2):
        left, right = groups[a], groups[b]
        i, j, d = mutual_matches(left[1], left[2], right[1], right[2], distance)
        same_segment = left[0]['segment'] == right[0]['segment']
        held_edge = left[3][i] | right[3][j]
        checks.append(dict(groups=[left[0]['group'], right[0]['group']], same_routing_segment=same_segment,
                           reciprocal_matches=len(d), matches_with_fit_heldout_bins=int(held_edge.sum()),
                           median_separation_m=float(np.median(d)) if len(d) else None,
                           p95_separation_m=float(np.percentile(d, 95)) if len(d) else None))
        if same_segment:
            repeat[a][i] += 1
            repeat[b][j] += 1
            held_repeat[a][i[held_edge]] += 1
            held_repeat[b][j[held_edge]] += 1
    return repeat, held_repeat, checks


def build(source, replay, distance):
    from sensor_msgs.msg import Imu, LaserScan

    sys.path.insert(0, str(ROOT/'stage2'))
    solver = importlib.import_module('ping360_stream')
    events = {r['event']: r['source_ns'] for line in (source/'pilot.jsonl').read_text().splitlines()
              if 'source_ns' in (r := json.loads(line))}
    begin, end = events['task_started'], events['task_finished']
    packets = read_packets(replay, source, begin, end)
    (raw_bag,) = (source/'raw').glob('*.db3')
    with sqlite3.connect(raw_bag.as_uri() + '?mode=ro', uri=True) as db:
        timeline, epoch = read_timeline(db)
        raw = solver.old.native_rows(read_topic(db, solver.old.SONAR, LaserScan))
        imu = read_topic(db, solver.old.IMU, Imu)
    lever, basis = solver.old.mount(source)
    groups, local_only = [], []
    for k, packet in enumerate(packets):
        xy, normals, held, sweep_counts = pair_geometry(solver, raw, imu, lever, basis, packet)
        t0, t1 = packet['reference_ns'], packet['moving_ns']
        before, before_reason = timeline.at(t0)
        after, after_reason = timeline.at(t1)
        meta = dict(group=k, pair=[packet['reference_id'], packet['moving_id']],
                    anchors_s=[(t0-begin)/NS, (t1-begin)/NS], points_by_sweep=sweep_counts,
                    support_s=[(packet[key]-begin)/NS for key in ('support_first_ns', 'support_last_ns')],
                    anchor_status=[before_reason, after_reason])
        if before is None or after is None or before.segment != after.segment or timeline.invalid_between(
                packet['support_first_ns'], packet['support_last_ns']):
            local_only.append((dict(meta, reason='no continuous admitted routing across scan support'), xy, sweep_counts))
            continue
        points, nn, sigma = place_cloud(xy, normals, before)
        groups.append((dict(meta, segment=before.segment, placement_sigma_p95_m=float(np.percentile(sigma, 95))),
                       points, nn, held, sigma))

    repeat, held_repeat, checks = repeat_evidence(groups, distance)
    summary = dict(source=source.name, acoustic_replay=replay.name, task_s=(end-begin)/NS,
                   mode='offline estimate-only planar mosaic; no truth, free-space or 3D output',
                   geometry_frame='local_ned horizontal projection (north/east, metres)', clock_map_id=epoch,
                   max_pose_bracket_ms=MAX_GAP_NS/1e6, repeat_distance_m=distance,
                   normal_agreement_min=NORMAL_AGREEMENT, unobserved='unknown; no rays or free-space filled',
                   source_topics=[STATUS, ODOM, solver.old.SONAR, solver.old.IMU],
                   accepted_task_packets=len(packets), recorded_msis_beams=len(raw),
                   placed_groups=[g[0] for g in groups],
                   local_only_groups=[g[0] for g in local_only], independent_packet_checks=checks,
                   repeat_support_points=dict(Counter(int(v) for a in repeat for v in a)),
                   points_with_fit_heldout_repeat=sum(int(np.count_nonzero(v)) for v in held_repeat),
                   placed_surfels=sum(len(g[1]) for g in groups),
                   dependence='Nonoverlapping acoustic support, but embedded relative acoustics helped the source SVIn2. '
                              'Heldout bins are from the local acoustic fit only. Repetition is conditional, not independent accuracy.')
    return groups, local_only, repeat, held_repeat, summary


def write_result(out, groups, local_only, repeat, held_repeat, summary):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    out.mkdir(parents=True, exist_ok=False)
    with (out/'measured_xy.csv').open('x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['group', 'segment', 'north_m', 'east_m', 'pose_only_sigma_m', 'was_fit_heldout_bin',
                    'supporting_packets', 'other_packets_with_fit_heldout_evidence'])
        for (m, xy, _, own_held, sigma), num, held in zip(groups, repeat, held_repeat):
            w.writerows((m['group'], m['segment'], *p, u, int(o), n, h)
                        for p, u, o, n, h in zip(xy, sigma, own_held, num, held))
    (out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')

    fig, ax = plt.subplots(figsize=(8, 4), layout='constrained')
    maximum = max(int(v.max()) for v in repeat) if repeat else 1
    levels = max(2, maximum)
    colors = plt.get_cmap('viridis', levels)
    for (_, xy, _, _, _), support in zip(groups, repeat):
        ax.scatter(xy[:, 1], xy[:, 0], c=support, cmap=colors, vmin=1, vmax=levels, s=18)
    for n in range(1, maximum+1):
        ax.scatter([], [], color=colors(n-1), label=f'{n} contributing packet'+('s' if n > 1 else ''))
    ax.set(xlabel='Local east (m)', ylabel='Local north (m)', aspect='equal',
           title='T2 measured horizontal returns only\nBlank space is unknown, not free')
    ax.legend(loc='upper center', fontsize=9); ax.grid(alpha=.2)
    fig.savefig(out/'t2-planar-mosaic.png', dpi=150)
    plt.close(fig)

    if local_only:
        nplots = len(local_only)
        fig, axes = plt.subplots(math.ceil(nplots/2), min(nplots, 2),
                                 figsize=(7, 3.3*math.ceil(nplots/2)), layout='constrained',
                                 squeeze=False, sharex=True, sharey=True)
        for ax, (meta, xy, n) in zip(axes.flat, local_only):
            ax.scatter(xy[:n[0], 1], xy[:n[0], 0], s=12, label='First sweep')
            ax.scatter(xy[n[0]:, 1], xy[n[0]:, 0], s=12, label='Second sweep')
            ax.set(xlabel='Anchor-body right (m)', ylabel='Anchor-body forward (m)', aspect='equal',
                   title='Anchors %.2f–%.2f s' % tuple(meta['anchors_s']))
            ax.grid(alpha=.2)
        for ax in list(axes.flat)[nplots:]:
            ax.axis('off')
        axes.flat[0].legend(loc='center', fontsize=8)
        fig.suptitle('Independent local scan pairs, not attached to the mosaic')
        fig.savefig(out/'t2-local-only-windows.png', dpi=145)
        plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('replay', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--repeat-distance-m', type=float, default=.15,
                   help='point repeat gate, defaults to the B0 outline support radius')
    a = p.parse_args()
    if not math.isfinite(a.repeat_distance_m) or a.repeat_distance_m <= 0:
        p.error('repeat distance must be positive and finite')
    if a.output.exists() or a.output.with_name(a.output.name+'_failed').exists():
        p.error('use a new output directory')
    write_result(a.output, *build(a.source.resolve(), a.replay.resolve(), a.repeat_distance_m))


if __name__ == '__main__':
    main()
