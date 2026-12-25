import sqlite3
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip('rtabmap_msgs.msg')
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))

from audit_b0_loop_closure import MapInfo, event_audit, same_pose, spatial_links


def pose(x, degrees=0):
    return np.array((x, 0.0, 0.0)), Rotation.from_euler('z', degrees, degrees=True)


def test_nearby_private_future_stamped_tf_must_match_reported_correction():
    infos = [
        MapInfo(100_000_000, 300_000_000, 1, 0, 0, pose(0)),
        MapInfo(200_000_000, 400_000_000, 2, 0, 0, pose(0)),
        MapInfo(300_000_000, 500_000_000, 3, 1, 0, pose(0.07, 4)),
        MapInfo(400_000_000, 600_000_000, 4, 0, 0, pose(0.08, 4)),
    ]
    tf = [
        (470_000_000, 550_000_000, pose(0)),
        (520_000_000, 600_000_000, pose(0.07, 4)),
        (620_000_000, 700_000_000, pose(0.08, 4)),
    ]
    local = {i * 100_000_000: pose(0.01 * i) for i in range(1, 6)}
    feedback_receipts = [(i * 100_000_000 + 150_000_000, i * 100_000_000) for i in range(1, 6)]
    (event,) = event_audit(infos, tf, local, 100_000_000, 500_000_000, feedback_receipts)
    assert event['prior_matched_source_ns'] == 100_000_000
    assert event['has_exact_admitted_local_pose']
    assert event['map_correction_delta']['translation_m'] == pytest.approx(0.07)
    assert event['map_correction_delta']['rotation_deg'] == pytest.approx(4)
    assert event['matching_private_map_tf_change']['change_receipt_minus_info_ms'] == 20
    assert event['matching_private_map_tf_change']['after_tf_source_ns'] != event['source_ns']
    assert len(event['local_pose_steps']) == 4
    assert [s['translation_m'] for s in event['local_pose_steps']] == pytest.approx([0.01] * 4)
    assert len(event['local_pose_steps_around_tf_change_receipt']) == 3
    assert event['local_pose_steps_around_tf_change_receipt'][0]['from_ns'] == 200_000_000

    # A correction broadcast only after a later Info is no longer attributable.
    late_tf = [tf[0], (610_000_000, tf[1][1], tf[1][2])]
    assert event_audit(infos, late_tf, local, 1, 500_000_000)[0]['matching_private_map_tf_change'] is None


def test_proximity_and_zero_correction_are_not_positive_correction_evidence():
    basic = MapInfo(100, 200, 1, 0, 0, pose(0))
    proximity = MapInfo(200, 300, 2, 0, 1, pose(0.2))
    loop_no_change = MapInfo(300, 400, 3, 1, 0, pose(0.2))
    tf = [(200, 110, pose(0)), (300, 210, pose(0.2))]
    assert event_audit([basic, proximity], tf, {}, 1, 400) == []
    (event,) = event_audit([basic, proximity, loop_no_change], tf, {}, 1, 400)
    assert not event['map_correction_changed']
    assert not event['has_exact_admitted_local_pose']
    assert event['matching_private_map_tf_change'] is None
    assert event['local_pose_steps'] == []

    (spatial,) = event_audit([basic, proximity, loop_no_change], tf, {}, 1, 400, proximity=True)
    assert spatial['proximity_detection_id'] == 1
    assert 'loop_closure_id' not in spatial
    assert spatial['match_source_separation_s'] == pytest.approx(1e-7)
    assert spatial['matching_private_map_tf_change']['translation_m'] == pytest.approx(0.2)


def test_same_orientation_with_sign_flipped_quaternion_is_equal():
    p, r = pose(1.2, 6.5)
    assert same_pose((p, r), (p, Rotation.from_quat(-r.as_quat())))


def test_only_deduplicated_spatial_type_two_links_are_returned(tmp_path):
    db_path = tmp_path / 'rtabmap.db'
    assert spatial_links(db_path) is None
    with sqlite3.connect(db_path) as db:
        db.execute('CREATE TABLE Link(from_id, to_id, type)')
        db.executemany('INSERT INTO Link VALUES (?,?,?)', [(29, 80, 2), (80, 29, 2), (12, 80, 1), (79, 80, 0)])
    assert spatial_links(db_path) == {(29, 80)}
