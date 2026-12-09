"""Bound tests for the independent real B0 VIO-to-shadow adapter."""

from pathlib import Path
import csv
import io
import json
import math
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import shadow_svin2_adapter as adapter

TRIAL = Path(__file__).resolve().parents[2] / 'evidence/phase2/b0-vio-estimator-20261208/trial-03'


def pose(tick, p, q):
    return dict(stamp_ns=tick, available_ns=None, position_world_m=list(p), q_world_from_body_xyzw=q.as_quat().tolist())


def test_relative_axes_with_nontrivial_local_world_yaw_and_nose_pitch():
    theta = 0.63
    forward = np.array([math.cos(theta), math.sin(theta), 0.])
    right = np.array([math.sin(theta), -math.cos(theta), 0.])
    down = np.array([0., 0., -1.])
    p0 = np.array([11., -13., 29.])
    q0 = Rotation.from_euler('z', theta) * Rotation.from_euler('x', math.pi) * Rotation.from_euler('y', 0.2)
    yaw_clockwise = 0.37
    q1 = Rotation.from_euler('z', -yaw_clockwise) * q0
    p1 = p0 + .43*forward + .24*right + .12*down
    result = adapter.relative_edge(pose(1, p0, q0), pose(2, p1, q1))
    assert result['delta_xy_m'] == pytest.approx([.43, .24])
    assert result['delta_depth_m'] == pytest.approx(.12)
    assert result['delta_yaw_rad'] == pytest.approx(yaw_clockwise)
    assert result['available_ns'] is None


def test_vertical_body_axis_cannot_supply_relative_heading():
    with pytest.raises(ValueError, match='heading'):
        adapter.relative_edge(pose(1, [0, 0, 0], Rotation.from_euler('y', math.pi/2)),
                              pose(2, [0, 0, 0], Rotation.identity()))


def test_real_b0_audit_adapts_every_record_and_does_not_claim_arrival():
    result = adapter.adapt(TRIAL)
    assert result['total_optimized_poses'] == len(result['observations']) == 94
    assert len(result['relative_edges']) == 93
    assert result['observations'][0]['stamp_ns'] == 5926296239000
    assert result['observations'][-1]['stamp_ns'] - result['observations'][0]['stamp_ns'] == 14_090_000_000
    assert all(item['available_ns'] is None for item in result['observations']+result['relative_edges'])
    assert result['release_to_estimator_or_control'] is False
    assert set(result['input_sha256']) == {'report', 'command', 'poses', 'config'}


def test_real_b0_mask_recovery_does_not_fabricate_cross_gap_edge():
    first, last = 5930000000000, 5931800000000
    result = adapter.adapt(TRIAL, [[first, last]])
    before = [row for row in result['observations'] if row['segment_id'] == 0]
    after = [row for row in result['observations'] if row['segment_id'] == 1]
    assert before and after and result['excluded_pose_count'] == 13
    assert result['observations'] == before + after
    assert all(row['moving_ns'] < first or row['reference_ns'] >= last for row in result['relative_edges'])
    assert len(result['relative_edges']) == len(result['observations']) - 2


@pytest.mark.parametrize(('field', 'value', 'message'), [('frame_id', 'world_ned', 'frame'),
    ('child_frame_id', 'body', 'frame'), ('stamp_ns', '0', 'increasing'), ('x', 'nan', 'nonfinite'),
    ('qw', '12', 'not normalized')])
def test_altered_pose_fails_closed(field, value, message):
    row = next(csv.DictReader(io.StringIO((TRIAL/'poses.csv').read_text())))
    row[field] = value
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=adapter.POSE_COLUMNS)
    writer.writeheader()
    writer.writerow(row)
    with pytest.raises(ValueError, match=message):
        adapter.parse_poses(stream.getvalue().encode())


def test_configuration_and_playback_validate_truth_and_pose_conventions():
    summary, command = [json.loads((TRIAL/f).read_text()) for f in ('summary.json', 'command.json')]
    config = adapter.validate_replay(summary, command).read_bytes()
    for old, new in [(b'trackedBodyFrame: B', b'trackedBodyFrame: S'),
                     (b'isSonarUsed: false', b'isSonarUsed: true'),
                     (b'publishImuPropagatedState: false', b'publishImuPropagatedState: true')]:
        assert old in config
        with pytest.raises(ValueError, match='configuration'):
            adapter.validate_config(config.replace(old, new))
    command['player'].append('/bluerov2/odometry')
    with pytest.raises(ValueError, match='allowlist'):
        adapter.validate_replay(summary, command)
