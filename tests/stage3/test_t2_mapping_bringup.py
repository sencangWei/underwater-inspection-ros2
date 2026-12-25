import json
from pathlib import Path
import sqlite3
import sys

from nav_msgs.msg import Odometry
import pytest
from rclpy.serialization import serialize_message
from rtabmap_msgs.msg import Info
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_mapping_bringup import audit, INFO, OCTOMAP_3D_TOPIC, POSE, STATUS
from run_t2_window_replay import ALLOWED, MAPPING_SENSORS


def test_integration_extra_playback_only_adds_sensors():
    assert not set(ALLOWED)&set(MAPPING_SENSORS)
    assert set(MAPPING_SENSORS)=={
        '/bluerov2/stereo/left/camera_info','/bluerov2/stereo/right/camera_info',
        '/bluerov2/msis/last_beam',
    }
    assert '/bluerov2/odometry' not in ALLOWED
    assert not any(t.startswith('/stage2/feedback/') and t!='/stage2/feedback/svin2_pressure'
                   for t in ALLOWED)


@pytest.mark.parametrize('fresh,estimate', [(True,True),(False,True),(True,False)])
def test_map_requires_same_stamp_routed_full_estimate(tmp_path,fresh,estimate):
    source,out = tmp_path/'source',tmp_path/'out'
    bag = out/'derived'
    source.mkdir()
    bag.mkdir(parents=True)
    (source/'pilot.jsonl').write_text(
        '{"event":"task_started","source_ns":1000000000}\n'
        '{"event":"task_finished","source_ns":3000000000}\n')
    status = String(data=json.dumps(dict(feedback_source='svin2',truth_comparison=not estimate,
        time_status='valid' if fresh else 'invalid',full_state_valid=True,odometry_published=True,
        source_ns=2_000_000_000)))
    pose = Odometry()
    pose.header.stamp.sec = 2
    info = Info()
    info.header.stamp.sec = 2
    info.proximity_detection_id = 5
    with sqlite3.connect(bag/'derived_0.db3') as db:
        db.execute('CREATE TABLE topics(id INTEGER, name TEXT)')
        db.execute('CREATE TABLE messages(topic_id INTEGER, timestamp INTEGER, data BLOB)')
        for i,topic in enumerate((STATUS,POSE,INFO,OCTOMAP_3D_TOPIC,'/stage2/feedback/odometry')):
            db.execute('INSERT INTO topics VALUES (?,?)',(i,topic))
            msg = {STATUS:status,INFO:info}.get(topic,pose)
            db.execute('INSERT INTO messages VALUES (?,?,?)',(i,2_000_000_000,serialize_message(msg)))
    if fresh and estimate:
        ans = audit(source,out)
        assert ans['mapping_chain_exercised']
        assert (ans['global_loop_stamps'],ans['proximity_stamps'])==(0,1)
    else:
        with pytest.raises(ValueError,match='exact-stamp'):
            audit(source,out)
