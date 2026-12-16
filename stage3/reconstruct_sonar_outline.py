"""Offline measured MSIS outline in the admitted Stage 3 local map gauge.

Only the central ray is placed. Its Z coordinate reflects mounting and pose,
not the elevation of the reflecting surface. An optional output records
possible-hit bounds for veto-only path checks. No surfaces or free space
are reconstructed.
"""

import argparse
from collections import Counter
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

if __package__:
    from .local_mapping_odom import FLIP, ODOM, admitted_stamp, convert_odom, source_ns
    from .sonar_cloud import BEARING_STEP_DEG, project_msis_beam, sonar_mount
else:
    from local_mapping_odom import FLIP, ODOM, admitted_stamp, convert_odom, source_ns
    from sonar_cloud import BEARING_STEP_DEG, project_msis_beam, sonar_mount


DEFAULT_RUN = (Path(__file__).resolve().parents[1] /
               'evidence/phase2/stage2-acceptance-20261208/B0_svin2_15')
STATUS = '/stage2/feedback/status'
ODOMETRY = '/stage2/feedback/odometry'
BEAM = '/bluerov2/msis/last_beam'
MAX_GAP_NS = 115_000_000
SUPPORT_RADIUS_M = .15
SUPPORT_TIME_NS = 1_000_000_000


@dataclass(frozen=True)
class Pose:
    tick_ns: int
    segment: int
    xyz: tuple
    quat: tuple


def logged_statuses(states):
    """Separate consecutive valid states and record invalid source-clock intervals."""
    allowed, invalid = {}, []
    epoch = None
    was_valid = False
    bad_since = 0
    segment = 0
    last_clock = 0
    for state in states:
        mode_ok = state.get('feedback_source') == 'svin2' and state.get('truth_comparison') is False
        clock_id = state.get('clock_map_id') if mode_ok else None
        if clock_id and epoch is None:
            epoch = clock_id
        elif clock_id and clock_id != epoch:
            raise ValueError('one sonar map cannot span Stage 2 clock-map epochs')
        clock = state.get('source_clock_ns')
        if type(clock) is not int or clock < last_clock:
            raise ValueError('non-monotonic feedback source clock')
        last_clock = clock
        valid = bool(clock_id and state.get('time_status') == 'valid' and state.get('full_state_valid') is True)
        if valid and not was_valid:
            segment += 1
            invalid.append((bad_since, clock))
        elif not valid and was_valid:
            bad_since = clock
        tick = admitted_stamp(state) if valid else None
        if tick is not None:
            if tick in allowed or tick > clock:
                raise ValueError('repeated or future admitted pose stamp')
            allowed[tick] = segment
        was_valid = valid
    if not was_valid:
        invalid.append((bad_since, None))
    return allowed, tuple(invalid), epoch


class PoseTimeline:
    def __init__(self, samples, invalid):
        self.poses = tuple(sorted(samples, key=lambda p: p.tick_ns))
        self.ticks = np.array([pose.tick_ns for pose in self.poses], dtype=np.int64)
        if len(self.ticks) < 2 or np.any(np.diff(self.ticks) <= 0):
            raise ValueError('at least two distinct admitted poses are required')
        self.invalid = invalid

    def at(self, tick):
        if any(start <= tick and (end is None or tick < end) for start, end in self.invalid):
            return None, 'invalid_feedback_clock_interval'
        j = int(self.ticks.searchsorted(tick))
        if j < len(self.ticks) and self.ticks[j] == tick:
            pose = self.poses[j]
            return (np.asarray(pose.xyz), Rotation.from_quat(pose.quat), 0), 'exact_pose'
        if j == 0 or j == len(self.ticks):
            return None, 'no_pose_bracket'
        a, b = self.poses[j-1:j+1]
        gap = b.tick_ns-a.tick_ns
        if a.segment != b.segment:
            return None, 'crosses_invalid_feedback_segment'
        if gap > MAX_GAP_NS:
            return None, 'pose_gap_over_limit'
        weight = (tick-a.tick_ns)/gap
        p = (1-weight)*np.asarray(a.xyz) + weight*np.asarray(b.xyz)
        r = Slerp([0., 1.], Rotation.from_quat([a.quat, b.quat]))(weight)
        return (p, r, gap), 'interpolated_pose'


class SweepCounter:
    def __init__(self):
        self.index = 0
        self._last = None
        self._direction = 0

    def bearing(self, angle):
        if not math.isfinite(angle):
            return self.index
        if self._last is not None:
            delta = math.remainder(angle-self._last, 2*math.pi)
            if abs(delta) > math.radians(BEARING_STEP_DEG/2):
                direction = 1 if delta > 0 else -1
                if self._direction and direction != self._direction:
                    self.index += 1
                self._direction = direction
        self._last = angle
        return self.index


def place_center(ray, pose, mount_xyz, mount_axes):
    xyz, rotation, _ = pose
    return xyz + rotation.apply(FLIP.apply(mount_xyz + mount_axes @ ray))


def repeat_support(xyz, ticks, sweeps):
    """Count distinct nearby passes, excluding temporally adjacent turnarounds."""
    if not len(xyz):
        return np.empty((0,), dtype=np.int64)
    nearby = cKDTree(xyz[:, :2]).query_ball_point(xyz[:, :2], SUPPORT_RADIUS_M)
    return np.asarray([
        len({int(sweeps[i]), *(int(sweeps[j]) for j in indices
                             if abs(int(ticks[j])-int(ticks[i])) >= SUPPORT_TIME_NS)})
        for i, indices in enumerate(nearby)
    ], dtype=np.int64)


def reconstruct(source, *, obstacle_bounds=False):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    (bag,) = (source/'raw').glob('*.db3')
    rig = source/'config_snapshot'/'robot.scn'
    mount_xyz, mount_axes = sonar_mount(rig)
    if obstacle_bounds:
        if __package__:
            from .sonar_obstacle_evidence import BeamEnvelope
        else:
            from sonar_obstacle_evidence import BeamEnvelope
        envelope = BeamEnvelope.from_scene(rig)
        body_flu_axes = FLIP.apply(mount_axes.T)
    counts = Counter()
    positions, ticks, sweep_ids, gaps = [], [], [], []
    horizontal_margins, possible_z = [], []
    with sqlite3.connect(f'{bag.as_uri()}?mode=ro', uri=True) as db:
        def messages(topic, msg_type):
            rows = db.execute('SELECT data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name=?) '
                              'ORDER BY timestamp,id', (topic,))
            for raw, in rows:
                yield deserialize_message(raw, msg_type)

        allowed, invalid, epoch = logged_statuses(json.loads(msg.data) for msg in messages(STATUS, String))
        samples = []
        for msg in messages(ODOMETRY, Odometry):
            tick = source_ns(msg.header.stamp)
            if tick not in allowed:
                counts['odom_not_admitted'] += 1
                continue
            try:
                pose = convert_odom(msg).pose.pose
            except ValueError:
                counts['odom_invalid_fields'] += 1
                continue
            p, q = pose.position, pose.orientation
            samples.append(Pose(tick, allowed[tick], (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
        timeline = PoseTimeline(samples, invalid)
        passes = SweepCounter()
        last_tick = 0
        for scan in messages(BEAM, LaserScan):
            counts['original_beams'] += 1
            tick = source_ns(scan.header.stamp)
            if tick <= last_tick:
                counts['non_increasing_beam_stamp'] += 1
                continue
            last_tick = tick
            ray, gate = project_msis_beam(scan)
            counts[gate] += 1
            if not gate.startswith('invalid_native_'):
                sweep = passes.bearing(scan.angle_min)
            if ray is None:
                continue
            pose, gate = timeline.at(tick)
            counts[gate] += 1
            if pose is None:
                continue
            ray = np.asarray(ray)
            center = place_center(ray, pose, mount_xyz, mount_axes)
            positions.append(center)
            if obstacle_bounds:
                beam_axes = pose[1].apply(body_flu_axes).T
                h, z = envelope.offsets(ray, beam_axes)
                horizontal_margins.append(h)
                possible_z.append((center[2]-z, center[2]+z))
            ticks.append(tick)
            sweep_ids.append(sweep)
            gaps.append(pose[2])

    xyz = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    tick_ns = np.asarray(ticks, dtype=np.int64)
    sweep_id = np.asarray(sweep_ids, dtype=np.int64)
    support = repeat_support(xyz, tick_ns, sweep_id)
    arrays = dict(xyz=xyz, tick_ns=tick_ns, sweep_id=sweep_id, support_sweeps=support,
                  bracket_gap_ns=np.asarray(gaps, dtype=np.int64), anchor_tick_ns=timeline.ticks[0], frame=ODOM)
    summary = dict(source_run=source.name, bag=str(bag), input_topics=[STATUS, ODOMETRY, BEAM],
                   scene_fields_used=['MSIS sensor mount translation and rotation'], truth_used=False,
                   frame=ODOM, feedback_source='svin2', clock_map_id=epoch, admitted_poses=len(samples),
                   anchor_tick_ns=int(timeline.ticks[0]), invalid_source_clock_intervals_ns=invalid,
                   bracket_gap_limit_ns=MAX_GAP_NS, counts=dict(counts), placed_beams=len(xyz),
                   measured_sweep_count=passes.index+1, placed_sweeps=len(set(sweep_ids)),
                   repeatability=dict(kind='horizontal distinct sweep count including own pass; not calibrated confidence',
                                      radius_m=SUPPORT_RADIUS_M, min_other_sweep_time_from_hit_ns=SUPPORT_TIME_NS,
                                      at_least_two_sweeps=int(np.count_nonzero(support >= 2))),
                   geometry='central-ray detections only; no elevation, extrusion, surface fill or clearance')
    if obstacle_bounds:
        arrays.update(horizontal_margin_m=np.asarray(horizontal_margins,dtype=float),
                      possible_z_m=np.asarray(possible_z,dtype=float).reshape(-1,2))
        summary['scene_fields_used'].extend(('MSIS horizontal and vertical beam widths','MSIS range grid'))
        summary['obstacle_bounds'] = dict(
            scope='nominal angular envelope and range-bin uncertainty; not measured height or occupied volume',
            horizontal_width_deg=math.degrees(2*envelope.half_horizontal_rad),
            vertical_width_deg=math.degrees(2*envelope.half_vertical_rad),
            nominal_half_range_bin_m=envelope.half_bin_m,
            excludes_pose_and_calibration_uncertainty=True)
    return arrays, summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source_run', type=Path, nargs='?', default=DEFAULT_RUN)
    ap.add_argument('output', type=Path)
    ap.add_argument('--obstacle-bounds', action='store_true',
                    help='add nominal possible-hit bounds without estimating any reflection height')
    args = ap.parse_args()
    arrays, summary = reconstruct(args.source_run.resolve(), obstacle_bounds=args.obstacle_bounds)
    args.output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(args.output/'sonar_outline.npz', **arrays)
    payload = json.dumps(summary, ensure_ascii=False, indent=2) + '\n'
    (args.output/'sonar_summary.json').write_text(payload)
    print(payload, end='')


if __name__ == '__main__':
    main()
