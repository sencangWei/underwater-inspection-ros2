import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from shadow_svin2 import Edge, Shadow, visual_edges


def move(source, a, b, *, delivery=None, xy=(1., 0.), yaw=0., support=()):
    return Edge(source, a, b, delivery, xy, .1, yaw, support)


def test_realistic_contiguous_relative_source_switch_preserves_gauge():
    engine = Shadow()
    vis = engine.ingest(move('svin2', 1, 2, yaw=math.pi/2))
    sonar = engine.ingest(move('msis_imu_pressure', 2, 3, delivery=3))
    restored = engine.ingest(move('svin2', 3, 4))
    assert vis['segment_relative_pose'][:2] == [1.,0.]
    assert sonar['outcome'] == restored['outcome'] == 'same_anchor_source_handoff'
    assert restored['segment_relative_pose'][:2] == pytest.approx([1.,2.])
    assert restored['segment'] == vis['segment'] == 1


def test_missing_horizontal_is_not_filled_and_unknown_gap_is_not_joined():
    engine = Shadow()
    engine.ingest(move('svin2', 1, 2))
    missing = engine.ingest(Edge('imu_pressure_only', 2, 3, 3, depth_m=.2))
    assert missing['outcome'] == 'partial_only_no_horizontal_update'
    assert 'segment_relative_pose' not in missing
    assert missing['relative_depth_m'] == .2
    result = engine.ingest(move('svin2', 3, 4, xy=(.1, .2)))
    assert result['outcome'] == 'new_relative_segment_unknown_gap'
    assert result['segment_relative_pose'][:2] == [.1,.2]
    assert result['segment'] == 2 and not result['absolute_location_known']


def test_late_edges_do_not_rewind_shadow_state():
    engine = Shadow()
    engine.ingest(move('svin2', 10, 20))
    newer = engine.ingest(move('svin2', 20, 30))
    late = engine.ingest(move('msis_imu_pressure', 10, 30, delivery=35))
    assert late['outcome'] == 'late_or_overlapping_anchor_not_applied'
    assert list(engine.state) == newer['segment_relative_pose']


def test_identical_edge_cannot_be_reapplied_and_shared_beam_is_not_independent():
    engine = Shadow()
    edge = move('msis_imu_pressure', 10, 20, delivery=22, support=((8,14),(14,22)))
    engine.ingest(edge)
    assert engine.ingest(edge)['outcome'] == 'duplicate_observation_not_reapplied'
    next_edge = move('msis_imu_pressure', 20, 30, delivery=33, support=((22,33),))
    receipt = engine.ingest(next_edge)
    assert receipt['shared_sample_support']
    assert not receipt['independent_covariance_added']


def test_source_time_is_not_replaced_by_availability():
    result = Shadow().ingest(move('msis_imu_pressure', 10, 20, delivery=29))
    assert (result['moving_ns'],result['source_available_ns']) == (20,29)
    assert Shadow().ingest(move('svin2', 10, 20))['source_available_ns'] is None
    with pytest.raises(ValueError, match='before its moving anchor'):
        move('msis_imu_pressure', 10, 20, delivery=19)


def test_visual_fault_mask_removes_only_native_edges_intersecting_removed_stamps():
    stamps = [n * 10**9 for n in (1,2,3,4,5)]
    fake = {'observations': [{'stamp_ns': t} for t in stamps],
            'relative_edges': [dict(reference_ns=a, moving_ns=b, available_ns=None, delta_xy_m=[1,1],
                                    delta_depth_m=0, delta_yaw_rad=0) for a,b in zip(stamps,stamps[1:])]}
    edges, removed = visual_edges(fake, (1.5,2.5))
    assert removed == [stamps[2]]
    assert [(e.reference_ns,e.moving_ns) for e in edges] == [(stamps[0],stamps[1]),(stamps[3],stamps[4])]
