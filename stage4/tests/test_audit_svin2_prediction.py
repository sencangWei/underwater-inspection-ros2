from dataclasses import replace
import json
from pathlib import Path
import sqlite3
import sys

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from audit_hold_smoke_truth import Odom
import audit_svin2_prediction as audit


MS = 1_000_000
ANCHOR = 4_000_000_000
ODOM = Odom(('world','world'), (1.,2.,3.), (0.,0.,0.,1.), (0.,0.,0.))


def prediction(stamp_ms, lag_ms=0, **changes):
    row = dict(source_ns=ANCHOR+stamp_ms*MS, anchor_ns=ANCHOR, clock_ns=ANCHOR+(stamp_ms+lag_ms)*MS,
               position_world_m=[0.,0.,0.], velocity_world_mps=[.1,0.,0.],
               orientation_world_from_imu_xyzw=[0.,0.,0.,1.], control_valid=False)
    return dict(row, **changes)


def evaluate(rows, imu_ms, corrections=None, native_quality=None):
    base = [(ANCHOR, ODOM)]
    base.extend(corrections or ())
    quality = [dict(source_ns=t,horizontal_valid=True) for t,_ in base]
    return audit.audit_rows(rows, (ANCHOR+t*MS for t in imu_ms), base,
                            quality if native_quality is None else native_quality)


def test_separate_imu_arrival_age_and_original_optimized_anchor_age():
    rows = [prediction(190,40),prediction(210,40),prediction(220,30),prediction(240,20)]
    result = evaluate(rows,[190,210,220,240])
    assert result['qualified_shadow_samples'] == 3
    assert result['imu_age_at_publish_ms']['max_ms'] == 40
    assert result['anchor_age_at_publish_ms']['max_ms'] == 260
    assert result['propagation_horizon_ms']['max_ms'] == 240
    assert result['rejection_reasons'] == {'anchor_age_exceeds_250_ms':1}
    assert result['control_qualified'] is False


def test_original_imu_tick_and_health_verified_optimized_anchor_are_required():
    rows = [prediction(20),prediction(21),prediction(40, anchor_ns=ANCHOR+MS)]
    result = evaluate(rows,[20,40])
    assert result['qualified_shadow_samples'] == 1
    assert result['rejection_reasons'] == {'no_exact_raw_imu_stamp':1,'no_exact_valid_native_anchor':1}
    invalid = evaluate(rows[:1], [20], native_quality=[dict(source_ns=ANCHOR,horizontal_valid=False)])
    assert invalid['qualified_shadow_samples'] == 0


def test_unobserved_imu_ticks_and_qualified_dropout_are_not_averaged_away():
    result = evaluate([prediction(t,10) for t in (20,40,100,120)], range(0,141,20))
    assert result['raw_imu_without_prediction_between_first_and_last'] == 2
    assert result['qualified_gaps_above_50_ms'] == 1
    assert result['max_gap_between_qualified_ms'] == 60
    assert result['longest_consecutive_qualified_span_s'] == .02
    assert result['qualified_ages_at_replacement_ms']['max_ms'] == 70


def test_does_not_promote_future_or_malformed_messages():
    rows = [prediction(20,control_valid=True),prediction(40,-1),prediction(60,41),
            prediction(80,orientation_world_from_imu_xyzw=[0.,0.,0.,0.])]
    result = evaluate(rows,[20,40,60,80])
    assert result['qualified_shadow_samples'] == 0
    assert result['rejection_reasons'] == dict(not_explicitly_non_commanding=1,
        not_forward_and_causal=1,imu_age_exceeds_40_ms=1,invalid_orientation=1)


def test_exact_same_gauge_comparison_ignores_shifted_stamp_and_other_frames():
    rows = [prediction(t,10) for t in (20,40,60)]
    corrections = [(ANCHOR+20*MS,ODOM), (ANCHOR+40*MS+1,ODOM),
                   (ANCHOR+60*MS,replace(ODOM,frames=('world_ned','body')))]
    result = evaluate(rows,[20,40,60],corrections)
    comparison = result['native_correction_comparison']
    assert comparison['position_difference_m']['n'] == 1
    assert comparison['position_difference_m']['max'] == pytest.approx(14**.5)
    assert comparison['velocity_difference_mps']['median'] == .1


def test_bag_paths_reject_unsealed_or_open_sqlite_even_with_metadata(tmp_path):
    with pytest.raises(ValueError,match='stopped, sealed'):
        audit.bag_parts(tmp_path)
    meta = dict(storage_identifier='sqlite3',relative_file_paths=['sample.db3'],topics_with_message_count=[])
    (tmp_path/'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':meta}))
    part = tmp_path/'sample.db3'; part.touch()
    assert audit.bag_parts(tmp_path) == ([part],{})
    (tmp_path/'sample.db3-wal').touch()
    with pytest.raises(ValueError,match='apparently open SQLite'):
        audit.bag_parts(tmp_path)


def test_ros_cdr_sealed_bag_keeps_same_stamped_native_anchor_and_raw_imu(tmp_path):
    serialization = pytest.importorskip('rclpy.serialization')
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    nav, imu = Odometry(), Imu()
    nav.header.frame_id = nav.child_frame_id = 'world'
    nav.header.stamp.sec, nav.header.stamp.nanosec = divmod(ANCHOR,1_000_000_000)
    nav.pose.pose.orientation.w = 1.
    row = prediction(20, 5)
    imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(row['source_ns'],1_000_000_000)
    payloads = {audit.NATIVE:nav, audit.IMU:imu, audit.PREDICTION:String(data=json.dumps(row)),
                audit.NATIVE_QUALITY:String(data=json.dumps({'source_ns':ANCHOR,'horizontal_valid':True}))}
    part = tmp_path/'sample.db3'
    with sqlite3.connect(part) as db:
        db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name,type,serialization_format)')
        db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id,timestamp,data)')
        for i,(topic,msg) in enumerate(payloads.items(),1):
            db.execute('INSERT INTO topics VALUES(?,?,?,?)',(i,topic,audit.TYPES[topic],'cdr'))
            db.execute('INSERT INTO messages VALUES(?,?,?,?)',(i,i,1000+i,serialization.serialize_message(msg)))
    meta = dict(storage_identifier='sqlite3',relative_file_paths=[part.name],topics_with_message_count=[
        dict(topic_metadata={'name':topic},message_count=1) for topic in audit.TYPES])
    path = tmp_path/'metadata.yaml'
    path.write_text(yaml.safe_dump({'rosbag2_bagfile_information':meta}))
    data = audit.read_topics(tmp_path)
    result = audit.audit_rows(*(data[key] for key in (audit.PREDICTION,audit.IMU,audit.NATIVE,audit.NATIVE_QUALITY)))
    assert result['qualified_shadow_samples'] == 1
    assert result['imu_age_at_publish_ms']['max_ms'] == 5.
    meta['topics_with_message_count'][0]['message_count'] = 2
    path.write_text(yaml.safe_dump({'rosbag2_bagfile_information':meta}))
    with pytest.raises(ValueError,match='counts disagree'):
        audit.read_topics(tmp_path)
