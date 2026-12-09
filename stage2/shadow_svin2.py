#!/usr/bin/env python3
"""Isolated two-anchor relative odometry companion. No estimator or control publisher."""

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path


FRAME = 'local segment, gravity-level forward/right/down, yaw positive clockwise'


@dataclass(frozen=True)
class Edge:
    source: str
    reference_ns: int
    moving_ns: int
    available_ns: int | None
    xy_m: tuple | None = None
    depth_m: float | None = None
    yaw_rad: float | None = None
    support: tuple = ()

    def __post_init__(self):
        if type(self.reference_ns) is not int or type(self.moving_ns) is not int or not (
                0 < self.reference_ns < self.moving_ns):
            raise ValueError('need two ordered actual source anchors')
        if self.available_ns is not None and (type(self.available_ns) is not int or
                                               self.available_ns < self.moving_ns):
            raise ValueError('measurement cannot be ready before its moving anchor is sampled')
        if self.source not in ('svin2', 'msis_imu_pressure', 'imu_pressure_only'):
            raise ValueError('unknown measurement source')
        if self.xy_m is not None and (len(self.xy_m) != 2 or self.yaw_rad is None):
            raise ValueError('horizontal pose requires a correctly framed planar heading increment')
        values = (*(self.xy_m or ()), self.depth_m, self.yaw_rad)
        if any(v is not None and (not isinstance(v, (float, int)) or not math.isfinite(v)) for v in values):
            raise ValueError('relative pose contains a nonfinite component')
        if any(a > b for a, b in self.support):
            raise ValueError('invalid measurement support interval')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Shadow:
    """Propagate observability along edges without updating old outputs or weighting correlated sweeps."""

    def __init__(self):
        self.trace = []
        self.seen = set()
        self.head = None
        self.last_source = None
        self.last_delivery = None
        self.segment = 0
        self.state = None
        self.support = []

    def ingest(self, edge):
        delivery = edge.available_ns if edge.available_ns is not None else edge.moving_ns
        event = dict(source=edge.source, reference_ns=edge.reference_ns, moving_ns=edge.moving_ns,
                     source_available_ns=edge.available_ns, replay_order_ns=delivery,
                     event_uses_recorded_availability=edge.available_ns is not None,
                     relative_depth_m=edge.depth_m, relative_yaw_rad=edge.yaw_rad,
                     absolute_location_known=False, command_safe=False)
        key = (edge.source, edge.reference_ns, edge.moving_ns)
        if key in self.seen:
            outcome = 'duplicate_observation_not_reapplied'
        elif self.last_delivery is not None and delivery < self.last_delivery:
            outcome = 'delivery_order_regression_not_applied'
        elif self.head is not None and (edge.moving_ns <= self.head or edge.reference_ns < self.head):
            outcome = 'late_or_overlapping_anchor_not_applied'
        elif edge.xy_m is None:
            outcome = 'partial_only_no_horizontal_update'
        else:
            linked = self.head == edge.reference_ns
            source_transition = self.last_source is not None and self.last_source != edge.source
            if not linked:
                self.segment += 1
                self.state = (0., 0., 0., 0.)
            x, y, z, yaw = self.state
            dx, dy = edge.xy_m
            c, s = math.cos(yaw), math.sin(yaw)
            projected_depth = None if z is None or edge.depth_m is None else z + edge.depth_m
            self.state = (x+c*dx-s*dy, y+s*dx+c*dy, projected_depth, wrap(yaw+edge.yaw_rad))
            correlated = any(max(a, c) <= min(b, d)
                             for a, b in edge.support for c, d in self.support)
            self.support.extend(edge.support)
            self.head = edge.moving_ns
            self.last_source = edge.source
            outcome = ('same_anchor_source_handoff' if linked and source_transition else
                       'same_segment_relative_update' if linked else
                       'initial_relative_segment' if self.segment == 1 else
                       'new_relative_segment_unknown_gap')
            event.update(segment=self.segment, start_of_segment=not linked,
                         connected_to_previous_horizontal_state=linked, segment_relative_pose=list(self.state),
                         shared_sample_support=correlated, independent_covariance_added=False)
        self.seen.add(key)
        self.last_delivery = max(delivery, self.last_delivery if self.last_delivery is not None else delivery)
        event['outcome'] = outcome
        self.trace.append(event)
        return event


def acoustic_edges(fusion, acoustic):
    if fusion.get('drop') != 'none' and fusion.get('drop') != 'sonar':
        raise ValueError('unexpected shadow T2 source mask')
    if fusion.get('release_to_estimator_or_control') or acoustic.get('release_to_estimator_or_control'):
        raise ValueError('refusing artifacts outside isolated experimental scope')
    scans = {scan['scan_id']: scan for scan in acoustic['scans']}
    measurements = {(pair['reference_id'],pair['moving_id']): pair for pair in acoustic['pairs']}
    out = []
    for entry in fusion['pairs']:
        a, b = entry['anchor_stamps_ns']
        trace_id = (entry['reference_id'], entry['moving_id'])
        pair = measurements[trace_id]
        anchored_to = tuple(scans[k].get('anchor_ns') or scans[k]['geometric_anchor_ns'] for k in trace_id)
        if anchored_to != (a,b):
            raise ValueError('compound report and sonar source anchors do not match')
        x, y, depth = (entry['translation'][k]['value'] for k in ('x_forward_m','y_right_m','z_down_m'))
        rotation = entry['relative_body_rotation_quat_xyzw']['value']
        # Planar heading is used only with an accepted relative acoustic frame, already IMU-aligned.
        # In a partial interval, a raw body quaternion need not equal gravity-leveled planar yaw.
        observed = {'imu_relative_quat_xyzw': rotation,
                    'observed_horizontal_axes_m': {axis: value for axis, value in
                                                   (('x_forward', x), ('y_right', y)) if value is not None}}
        avail = entry['required_source_ns_for_listed_components']
        if x is not None and y is not None:
            transform = pair['T_reference_moving']
            if (pair['status'] != 'accepted' or transform is None or entry['horizontal_sources'] != ['sonar'] or
                    (transform['x_m'],transform['y_m']) != (x,y) or avail is None or
                    avail < pair['all_input_source_ns']):
                raise ValueError('horizontal edge not supported by frozen acoustic source')
            support = tuple((scans[k]['start_ns'], scans[k]['end_ns']) for k in trace_id)
            edge = Edge('msis_imu_pressure', a, b, avail, (x,y), depth, transform['yaw_rad'], support)
        else:
            edge = Edge('imu_pressure_only', a, b, avail, depth_m=depth)
        out.append((edge, observed))
    return out


def visual_edges(artifact, gap_s):
    observed = artifact['observations']
    rows = artifact['relative_edges']
    if len(observed) < 2:
        raise ValueError('need B0 relative source observations')
    stamps = [r['stamp_ns'] for r in observed]
    if any(b <= a for a,b in zip(stamps,stamps[1:])):
        raise ValueError('nonmonotonic visual stamps')
    if [(r['reference_ns'], r['moving_ns']) for r in rows] != list(zip(stamps,stamps[1:])):
        raise ValueError('visual report must provide only original consecutive edges')
    hidden = set()
    if gap_s is not None:
        low, high = gap_s
        if not 0 < low < high:
            raise ValueError('mask range must have positive, ordered bounds')
        hidden = {t for t in stamps if low <= (t-stamps[0])*1e-9 < high}
    return ([Edge('svin2', r['reference_ns'],r['moving_ns'], r['available_ns'], tuple(r['delta_xy_m']),
                  r['delta_depth_m'],r['delta_yaw_rad']) for r in rows
             if r['reference_ns'] not in hidden and r['moving_ns'] not in hidden], sorted(hidden))


def report(edges):
    shadow = Shadow()
    for edge, extra in sorted(edges, key=lambda v: (v[0].available_ns or v[0].moving_ns,
                                                   v[0].moving_ns, v[0].source)):
        shadow.ingest(edge).update(extra)
    return dict(scope='offline shadow segment-relative odometry; no ROS publisher, global rebase or control input',
                frame=FRAME, segments=shadow.segment, events=shadow.trace,
                global_or_control_ready=False, calibrated_covariance=None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('t2', 'visual'))
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--acoustic', type=Path)
    parser.add_argument('--hide-s', nargs=2, type=float)
    args = parser.parse_args()
    data = json.loads(args.input.read_text())
    if args.mode == 't2':
        if args.acoustic is None or args.hide_s is not None:
            parser.error('T2 mode requires a separate frozen acoustic artifact')
        raw = args.acoustic.read_bytes()
        if hashlib.sha256(raw).hexdigest() != data['sonar_sha256']:
            parser.error('T2 relative state does not reference this acoustic artifact')
        exported = report(acoustic_edges(data, json.loads(raw)))
    else:
        if args.acoustic is not None:
            parser.error('do not mix acoustic and B0 coordinate gauges')
        if data.get('release_to_estimator_or_control') is not False or data.get('channel') != '/stage2_vio/okvis_odometry':
            parser.error('expected the isolated optimized-vision adapter schema')
        edges, removed = visual_edges(data, args.hide_s)
        exported = report((edge,{}) for edge in edges)
        exported.update(hidden_visual_source_stamps_ns=removed, injection_interval_s=args.hide_s,
                        recorded_visual_publish_latency_available=False)
    exported['input_sha256'] = hashlib.sha256(args.input.read_bytes()).hexdigest()
    with args.output.open('x') as target:
        json.dump(exported, target, indent=2, allow_nan=False)
        target.write('\n')
