from array import array
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_flat_avoidance import (CONTACT_PREFIX, FRAME, GRID_TOPIC, LEASE_TOPIC,
                                  MAP_TOPIC, PLAN_TOPIC, audit)


def test_audit_rejects_unsealed_and_nonflat_inputs_before_opening_sqlite(tmp_path):
    (tmp_path/'summary.json').write_text(json.dumps(dict(case='B0',feedback_source='svin2',
                                                         process_exit={'bag':0})))
    (tmp_path/'raw').mkdir()
    (tmp_path/'raw/a.db3').write_text('not sqlite')
    (tmp_path/'config_snapshot').mkdir()
    with pytest.raises(ValueError,match='flat Nav2 profile'):
        audit(tmp_path)
    (tmp_path/'config_snapshot/flat_nav2.yaml').touch()
    with pytest.raises(ValueError,match='sealed'):
        audit(tmp_path)


def test_exact_stamp_only_candidate_link_through_actual_cdr_bag(tmp_path):
    pytest.importorskip('octomap_msgs.msg')
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path as PathMessage
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import serialize_message
    from std_msgs.msg import Header, String
    from visualization_msgs.msg import Marker

    (tmp_path/'summary.json').write_text(json.dumps(dict(case='B0',feedback_source='svin2',
                                                         process_exit={'bag':0},completed=False)))
    (tmp_path/'raw').mkdir()
    (tmp_path/'raw/metadata.yaml').touch()
    (tmp_path/'config_snapshot').mkdir()
    (tmp_path/'config_snapshot/flat_nav2.yaml').touch()
    event = dict(event='run_failed',source_ns=13_000_000_000,feedback_source='svin2',
                 reason='scene_contact')
    (tmp_path/'pilot.jsonl').write_text(json.dumps(event)+'\n')
    details = dict(kind='tracking_job_completed',planner='SmacPlanner2D',result='certified_nav2_path',
                   source_stamp_ns=12_000_000_000,latest_native_ns=12_000_000_000,direct_certified=False)
    (tmp_path/'live_3d_actual_start.jsonl').write_text(json.dumps(details)+'\n')
    with sqlite3.connect(tmp_path/'raw/test.db3') as db:
        db.execute('CREATE TABLE topics (id INTEGER, name TEXT)')
        db.execute('CREATE TABLE messages (id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB)')
        header = Header(stamp=Time(sec=12),frame_id=FRAME)
        octree = Octomap(header=header,id='ColorOcTree',resolution=.1,data=array('b',[4,9]))
        grid = OccupancyGrid(header=header,data=array('b',[-1,0,100,-1,0,0]))
        grid.info.map_load_time,grid.info.width,grid.info.height = header.stamp,3,2
        grid.info.resolution,grid.info.origin.orientation.w = .1,1.
        a,b = PoseStamped(header=header),PoseStamped(header=header)
        a.pose.position.z = b.pose.position.z = -2.5
        b.pose.position.x = .1
        path = PathMessage(header=header,poses=[a,b])
        wrong = PathMessage(header=Header(stamp=Time(sec=13),frame_id=FRAME),
                            poses=[PoseStamped(header=Header(stamp=Time(sec=13),frame_id=FRAME)) for _ in range(2)])
        lease = String(data=json.dumps(dict(native_payload_sha256=sha256(octree.data.tobytes()).hexdigest(),
                                            map_source_ns=12_000_000_000)))
        items = [(MAP_TOPIC,octree),(GRID_TOPIC,grid),(PLAN_TOPIC,path),(PLAN_TOPIC,wrong),
                 (LEASE_TOPIC,lease),(CONTACT_PREFIX+'pillar_main',Marker())]
        ids = {topic:i for i,topic in enumerate(dict(items),1)}
        db.executemany('INSERT INTO topics VALUES (?,?)',((i,t) for t,i in ids.items()))
        db.executemany('INSERT INTO messages VALUES (?,?,?,?)',
                       ((j,ids[topic],j,serialize_message(msg)) for j,(topic,msg) in enumerate(items,1)))
    result = audit(tmp_path)
    assert not result['survey_handoff_seen'] and result['post_handoff_motion'] is None
    assert result['contact_abort']
    assert result['contact_messages']=={CONTACT_PREFIX+'pillar_main':1}
    assert result['planner_jobs']['certified_detours_while_direct_segment_blocked']==1
    linkage = result['stamp_linkage']
    assert linkage['candidate_paths']==2
    assert linkage['candidates_with_one_exact_native_source_and_a_projection']==1
    assert linkage['guidance_with_exact_recorded_map_digest']==1
    assert linkage['candidate_links'][0]['measured_slab_depth_m']==2.5
    assert not linkage['candidate_links'][1]['trace_has_certified_path_at_stamp']
    pytest.importorskip('matplotlib')
    plot = tmp_path/'map.png'
    selected = audit(tmp_path,plot)['figure']
    assert selected['source_ns']==12_000_000_000 and selected['includes_candidate']
    assert plot.read_bytes().startswith(b'\x89PNG')
