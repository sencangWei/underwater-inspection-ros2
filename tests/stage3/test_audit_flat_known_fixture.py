from array import array
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import sys
from collections import defaultdict
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
import audit_flat_known_fixture as probe


def test_b1_current_requires_exact_pre_release_clock_order_and_bag_vectors():
    v = list(probe.EXPECTED_NED_MPS)
    events = [dict(event='b1_current_enabled',source_ns=10),
              dict(event='b1_current_requested',source_ns=20,velocity_ned_mps=v),
              dict(event='b1_current_applied',source_ns=21,request_source_ns=20,velocity_ned_mps=v),
              dict(event='support_release_requested',source_ns=22)]
    wire = SimpleNamespace(x=v[0],y=v[1],z=v[2])
    recorded = defaultdict(list,{probe.REQUEST_TOPIC:[(99,wire)],probe.APPLIED_TOPIC:[(100,wire)]})
    result = probe.fixed_current_evidence(events,recorded)
    assert result['passed'] and result['applied_before_support_release']
    events[-1]['source_ns'] = 21
    assert not probe.fixed_current_evidence(events,recorded)['passed']
    events[-1]['source_ns'] = 22
    recorded[probe.APPLIED_TOPIC].append((103,SimpleNamespace(x=0,y=-.3,z=0)))
    assert not probe.fixed_current_evidence(events,recorded)['passed']


def test_b1_station_no_goal_cannot_pass():
    result = probe.station_evidence([{'event':'live_bay_station_sample'}],None,{},{},{},[],{})
    assert result==dict(passed=False,samples=1,qualified_samples=0,hold_trace_samples=0)


def test_t5_seal_requires_explicit_matching_case(tmp_path):
    raw=tmp_path/'raw'
    raw.mkdir()
    part=raw/'raw_0.db3'
    part.touch()
    (raw/'metadata.yaml').touch()
    config=tmp_path/'config_snapshot'
    config.mkdir()
    (config/'flat_nav2.yaml').touch()
    summary={'case':'T5','feedback_source':'svin2','process_exit':{'bag':0}}
    (tmp_path/'summary.json').write_text(json.dumps(summary))
    with pytest.raises(ValueError,match='expected estimated-feedback B0'):
        probe.seal(tmp_path)
    assert probe.seal(tmp_path,case='T5')==(summary,[part])


def test_stationary_truth_is_not_an_executed_nav2_detour():
    stamp=1_000_000_000
    track=[(stamp,(0.,0.,2.5),0.)]
    motion=probe.score_motion(track,probe.POST_RADIUS_M,None,stamp,stamp)
    assert motion['planned_straight_spawn_goal_hits_post']
    assert not motion['physically_side_routed']
    assert motion['forward_post_axis_crossings']==[]
    assert not motion['terminal_hold']['offline_complete_10s']


def test_alignment_uses_startup_yaw_and_source_ticks():
    track=[(1_000_000_000,(0.,0.,0.),0.),(1_010_000_000,(1.,0.,0.),0.)]
    pose={1_005_000_000:((2.,3.3,0.),('local_ned','bluerov2/base_link'))}
    aligned=probe.estimate_alignment(track,pose,[2.,3.,0.,probe.math.pi/2])
    assert aligned['final_estimated_relative_ne_m']==pytest.approx((.3,0.))
    assert aligned['final_world_truth_relative_ne_m']==pytest.approx((.5,0.))
    assert aligned['final_estimate_minus_truth_ne_m']==pytest.approx((-.2,0.))


def test_stop_interval_counts_reason_switch_once_and_extends_last_to_terminal():
    events=[dict(source_ns=t*probe.NS,event='live_bay_tracking_stop',reason=r)
            for t,r in ((3,'A'),(5,'B'),(9,'A'))]
    events.insert(2,dict(source_ns=8*probe.NS,event='live_bay_tracking_started'))
    result=probe.stop_intervals(events,2*probe.NS,15*probe.NS)
    assert result['reason_entries']=={'A':2,'B':1}
    assert result['source_duration_s']=={'A':8.,'B':3.}
    assert result['total_source_stopped_s']==11.


def test_known_advice_may_predate_current_pose_and_map_but_not_use_truth():
    advice_map,advice_issued,current_map,current_pose,now=(1000,1030,1100,1110,1120)
    times=[v*1_000_000 for v in (advice_map,advice_issued,current_map,current_pose,now)]
    advice_map,advice_issued,current_map,current_pose,now=times
    frames=('local_ned','bluerov2/base_link')
    current_position=(.11,.02,2.5)
    goal=[2.5,.1,2.5]
    advice=dict(issued_ns=advice_issued,map_source_ns=advice_map,clock_map_id='clock1',
                native_payload_sha256='old',tf_sha256='stable',map_provenance=probe.PROVENANCE,
                motion_source='known_nav2_route_advice',
                known_nav2_route_ned_m=[[0.,0.,2.5],goal],goal_ned_m=goal)
    row=dict(source_ns=now,source_pose_ns=current_pose,actual_ned_m=list(current_position),
             map_source_ns=current_map,map_provenance=probe.PROVENANCE,goal_ned_m=goal)
    status=dict(feedback_source='svin2',truth_comparison=False,clock_map_id='clock1',frame_id=frames[0],
                child_frame_id=frames[1],time_status='valid',full_state_valid=True,horizontal_valid=True,
                reason='selected_source_admitted',source_ns=current_pose,sample_time_session_ns=current_pose)
    digests={current_map:{'stable'},current_pose:{'stable'}}

    def matches():
        return probe.control_sample_matches_advice(row,[advice_issued],[advice],
            {current_pose:(current_position,frames)},{current_pose:[status]},
            {current_map:{('new',.10)}},sorted(digests),digests)

    assert matches()
    status['truth_comparison']=True
    assert not matches()
    status['truth_comparison']=False
    digests[current_pose]={'changed'}
    assert not matches()
    digests[current_pose]={'stable'}
    row['source_ns']=advice_issued+probe.KNOWN_ADVICE_AGE_NS+1
    assert not matches()


def test_floating_geometry_and_cdr_links_distinguish_no_truth_path_control(tmp_path,monkeypatch):
    pytest.importorskip('octomap_msgs.msg')
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as PathMessage
    from octomap_msgs.msg import Octomap
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Header, String
    from tf2_msgs.msg import TFMessage
    import yaml
    from flat_nav2 import planner_config

    config=tmp_path/'config_snapshot'
    config.mkdir()
    (config/'flat_nav2.yaml').write_text(yaml.safe_dump(planner_config(known_fixture=True)))
    (config/'world.scn').write_text(f"""<scenario><include>
      <arg name="vehicle_name" value="bluerov2"/><arg name="xyz" value="-5.15 0 2.5"/>
      <arg name="rpy" value="0 0 0"/>
      </include><static name="{probe.KNOWN_CONTACT}" type="cylinder">
        <world_transform xyz="-3.75 0 3.45"/><dimensions radius="0.19"/>
      </static><contact name="collision_{probe.KNOWN_CONTACT}">
        <ros_publisher topic="{probe.CONTACT_PREFIX+probe.KNOWN_CONTACT}"/>
      </contact></scenario>""")
    raw=tmp_path/'raw'
    raw.mkdir()
    (raw/'metadata.yaml').touch()
    (tmp_path/'summary.json').write_text(json.dumps(dict(case='B0',feedback_source='svin2',
                                                         process_exit={'bag':0},completed=True)))
    (tmp_path/'graph.json').write_text(json.dumps({probe.TRUTH: {
        'publishers':[{'node':'stonefish_simulator'}],'subscribers':[{'node':'rosbag2_recorder'}]}}))
    events=[dict(event='task_finished',source_ns=12*probe.NS),dict(event='live_bay_tracking_sample',
                 source_ns=12*probe.NS+20_000_000,source_pose_ns=12*probe.NS,map_source_ns=12*probe.NS),
            dict(event='live_bay_goal_reached',source_ns=27*probe.NS,goal_hold_ns=10*probe.NS,
                 map_provenance=probe.PROVENANCE,goal_error_m=0.),
            dict(event='run_finished',source_ns=27*probe.NS)]
    (tmp_path/'pilot.jsonl').write_text(''.join(json.dumps(dict(r,feedback_source='svin2'))+'\n' for r in events))
    items=[]
    at=lambda n,frame: Header(stamp=Time(sec=n//probe.NS,nanosec=n%probe.NS),frame_id=frame)
    native_header=at(12*probe.NS,probe.FRAME)
    oc=Octomap(header=native_header,id='ColorOcTree',resolution=.1,data=array('b',[4,9]))
    grid=OccupancyGrid(header=native_header,data=array('b',[-1,0,100,-1,0,0]))
    grid.info.map_load_time,grid.info.width,grid.info.height=native_header.stamp,3,2
    grid.info.resolution,grid.info.origin.orientation.w=.1,1.
    a,b=PoseStamped(header=native_header),PoseStamped(header=native_header)
    b.pose.position.x=.1
    pose=Odometry(header=at(12*probe.NS,'local_ned'),child_frame_id='bluerov2/base_link')
    pose.pose.pose.orientation.w=1.
    tf=TransformStamped(header=native_header,child_frame_id='stage3_odom')
    tf.transform.rotation.w=1.
    nonce=probe.certificate_hash(probe.Rotation.identity(),(0.,0.,0.))
    lease=dict(issued_ns=12*probe.NS+10_000_000,map_source_ns=12*probe.NS,pose_source_ns=12*probe.NS,
               pose_ned_m=[0.]*3,pose_attitude_rpy=[0.]*3,pose_twist_frd=[0.]*6,clock_map_id='clock1',
               native_payload_sha256=sha256(oc.data.tobytes()).hexdigest(),native_resolution_m=oc.resolution,
               map_provenance=probe.PROVENANCE,tf_sha256=nonce,motion_source='nav2_short_segment')
    status=dict(feedback_source='svin2',truth_comparison=False,clock_map_id='clock1',frame_id='local_ned',
                child_frame_id='bluerov2/base_link',time_status='valid',full_state_valid=True,
                horizontal_valid=True,reason='selected_source_admitted',source_ns=12*probe.NS,
                sample_time_session_ns=12*probe.NS)
    items += [(probe.MAP_TOPIC,oc),(probe.KNOWN_GRID_TOPIC,grid),
              (probe.PLAN_TOPIC,PathMessage(header=native_header,poses=[a,b])),(probe.POSE,pose),
              (probe.STATUS,String(data=json.dumps(status))),(probe.LEASE_TOPIC,String(data=json.dumps(lease))),
              (probe.TF_TOPIC,TFMessage(transforms=[tf]))]
    oc2=Octomap(header=at(13*probe.NS,probe.FRAME),id='ColorOcTree',resolution=.1,data=array('b',[4,2]))
    items.append((probe.MAP_TOPIC,oc2))
    for topic in probe.CAMERAS:
        frame='bluerov2/camera_'+topic.split('/')[-2]
        items.extend((topic,CameraInfo(header=at(n*probe.NS,frame),height=720,width=1280)) for n in (12,13))
    for i in range(751):
        now=12*probe.NS+i*20_000_000
        f=min(1.,i/240)
        q=Odometry(header=at(now,'world_ned'),child_frame_id='bluerov2/odometry')
        q.pose.pose.position.x=-5.15+probe.KNOWN_GOAL_NE[0]*f
        q.pose.pose.position.y=probe.KNOWN_GOAL_NE[1]*f+.75*(4*f*(1-f))
        q.pose.pose.position.z=2.5
        items.append((probe.TRUTH,q))
    with sqlite3.connect(raw/'test.db3') as db:
        db.execute('CREATE TABLE topics (id INTEGER, name TEXT)')
        db.execute('CREATE TABLE messages (id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB)')
        ids={topic:i for i,topic in enumerate((*dict(items),probe.CONTACT_PREFIX+probe.KNOWN_CONTACT),1)}
        db.executemany('INSERT INTO topics VALUES (?,?)',((i,t) for t,i in ids.items()))
        db.executemany('INSERT INTO messages VALUES (?,?,?,?)',
                       ((j,ids[topic],j,serialize_message(msg)) for j,(topic,msg) in enumerate(items,1)))
    monkeypatch.setattr(probe,'audit_actuation',lambda _, **__: {})
    report=probe.audit(tmp_path)
    assert report['passed'], report
    assert report['native_coloroctree_stamps_with_same_stamp_720p_pair']==2
    assert report['exact_svin2_leases']==1
    assert report['physical_truth']['forward_post_axis_crossings'][0]['east_m']>.75
    assert report['physical_truth']['terminal_hold']['truth_samples']>=500
    assert report['contacts'][probe.CONTACT_PREFIX+probe.KNOWN_CONTACT]==0
def test_surveyed_source_checks_fixed_yaw_transform_and_raw_twist():
    import json
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    def pose(n,xy,q,velocity):
        m=Odometry()
        m.header.stamp.sec=n
        m.header.frame_id,m.child_frame_id='local_ned','bluerov2/base_link'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=(*xy,2.5)
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=q
        m.twist.twist.linear.x=velocity
        return (0,m)

    yaw=probe.Rotation.from_euler('z',.12)
    base_twist=.02
    a=[pose(i,(float(i),.15),(0.,0.,0.,1.),base_twist) for i in (1,2)]
    b=[pose(i,tuple(yaw.apply([float(i)-1.,0.,0.])[:2]),tuple(yaw.as_quat()),base_twist) for i in (1,2)]
    q=[(0,String(data=json.dumps(dict(source_ns=i*probe.NS,estimator_source=probe.FIDUCIAL_SOURCE,
             horizontal_valid=True,truth_comparison=False,reason='fiducial_stereo_admitted')))) for i in (1,2)]
    rows=[dict(event='live_bay_station_sample',source_pose_ns=2*probe.NS)]
    streams={probe.FIDUCIAL_POSE:a,probe.POSE:b,probe.FIDUCIAL_QUALITY:q}
    assert probe.surveyed_source_evidence(streams,rows,{})['passed']
    b[1][1].twist.twist.linear.x=.03
    assert not probe.surveyed_source_evidence(streams,rows,{})['passed']
