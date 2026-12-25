"""Focus on time/frame gates of the log-only live route probe."""
from array import array
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
import probe_live_bay_3d as probe
from probe_live_bay_3d import ENDPOINTS, latest_task, live_request, stable_alignment
from online_plan_handoff import LOCAL_FRAMES, LivePose
from volume_planner import FREE, Volume


def tf(translation=(0.,0.,0.), pitch=0.):
    return Rotation.from_euler('y',pitch),np.array(translation)


def test_native_map_needs_stable_bracketing_tf_within_point_one_second():
    tick=1_000_000_000
    assert stable_alignment({tick-50_000_000:tf()},tick) is None
    assert stable_alignment({tick-100_000_001:tf(),tick+1:tf()},tick) is None
    assert stable_alignment({tick-1:tf(),tick+1:tf(pitch=.01)},tick) is None
    one={tick-1:tf(),tick+30_000_000:tf()}
    alignment=stable_alignment(one,tick)
    assert alignment[-1]==(tick-1,tick+30_000_000)
    assert stable_alignment({tick:tf()},tick)[-1]==(tick,tick)


def test_open_pilot_log_can_be_read_without_changing_query(tmp_path):
    path=tmp_path/'pilot.jsonl'
    assert latest_task(path)==(None,None)
    rows=[{'event':'run_started','source_ns':3},{'event':'task_started','source_ns':5}]
    path.write_text(''.join(json.dumps(x)+'\n' for x in rows)+'{"event":"ta')
    assert latest_task(path)==(5,None)
    written=path.read_text().splitlines()[:2]
    path.write_text('\n'.join(written+[json.dumps({'event':'task_finished','source_ns':10})]))
    assert latest_task(path)==(5,10)


def test_fixed_depth_goal_uses_estimated_survey_anchor(tmp_path):
    path=tmp_path/'pilot.jsonl'
    event=dict(event='task_started',source_ns=12,anchor=[2.,3.,2.5,np.pi/2],
               feedback_source='svin2')
    path.write_text(json.dumps(event)+'\n')
    assert probe.flat_goal_from_task(path,12,(4.,1.))==pytest.approx((1.,7.))
    assert probe.flat_goal_from_task(path,13,(4.,1.)) is None
    path.write_text(json.dumps(dict(event,feedback_source='truth'))+'\n')
    assert probe.flat_goal_from_task(path,12,(4.,1.)) is None


def test_fixed_depth_slab_covers_tilted_map_plane_at_its_far_edge():
    volume=SimpleNamespace(origin=np.array([0.,-2.,1.]),step=.1,voxels=np.empty((50,40,2)))
    start=np.array([1.,0.,2.5])
    normal=np.array([.001,.002,-np.sqrt(1.-.001**2-.002**2)])
    slope,margin=probe.flat_plane_margin(volume,start,normal)
    assert margin>probe.FLAT_SLAB_HALF_HEIGHT_M
    for n in (0.,5.):
        for e in (-2.,2.):
            assert abs(slope@(np.array([n,e])-start[:2]))+probe.FLAT_SLAB_HALF_HEIGHT_M/abs(normal[2])<=margin+1e-10


def test_rolling_map_with_unobserved_goal_has_serializable_ready_result(monkeypatch):
    from volume_planner import FREE, UNKNOWN, Volume
    data=np.full((31,31,21),FREE)
    data[24:,:,:]=UNKNOWN
    volume=Volume(data,(-.5,-1.5,1.5),.10,'local_ned')
    monkeypatch.setattr(probe,'decode_volume',lambda *args,**kwargs:volume)
    published=[]
    planner=SimpleNamespace(publish_grid=lambda *args: published.append(args))
    request=SimpleNamespace(start_ned_m=(.5,0.,2.5),map_key=SimpleNamespace(source_ns=17))
    route,validator,note=probe.certify_flat_tracking_map(None,None,(*tf(),(17,17)),request,(2.,0.,2.5),
                                                        planner,rolling=True)
    assert route==() and validator and published[0][1]==17
    assert note['start_center_known'] is True and note['goal_center_known'] is False
    assert json.loads(json.dumps(note,allow_nan=False))['result']=='swept_map_ready'


@pytest.mark.parametrize('replan',[False,True])
def test_tracking_guidance_requires_finish_and_current_native_certificate(tmp_path,monkeypatch,replan):
    pilot=tmp_path/'pilot.jsonl'
    now=2_000_000_000
    digest='payload'; epoch='epoch'; stamp=now-100_000_000; pose_ns=now-30_000_000
    start=(0.,0.,3.)
    status={'clock_map_id':epoch,'source_ns':pose_ns}
    rows=[]
    trace=[]
    observer=SimpleNamespace(pilot=pilot,get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now)),
       latest_status=status,track_epoch=epoch,track_cache=None,track_running=None,
       track_path=((.02,0.,3.),probe.ENDPOINTS[1]),replan_on_native_map=replan,flat_planner=None,
       latest_native=(stamp,digest,.1),latest_tracking_message=object(),transform={stamp:tf()},
       routed_poses={pose_ns:(LOCAL_FRAMES,start)},map_epochs={stamp:epoch},max_map_age_ns=1_500_000_000,
       track_job_identity=None,track_attempt=None,decoder=None,track_last_event=None,persist=trace.append,
       guidance=SimpleNamespace(publish=lambda message:rows.append(json.loads(message.data))))
    observer.track_event=lambda *args,**details: probe.Observer.track_event(observer,*args,**details)
    def request(*args):
        key=probe.MapKey(stamp,'stage3_map',epoch,digest+':tf')
        return SimpleNamespace(map_key=key,start_ned_m=start,pose_source_ns=pose_ns),None
    monkeypatch.setattr(probe,'live_request',request)
    monkeypatch.setattr(probe,'certify_tracking_map',lambda *_: ((start,probe.ENDPOINTS[1]),lambda *_: True,{'decode_ms':1.}))
    observer.track_pool=SimpleNamespace(submit=lambda method,*args: SimpleNamespace(done=lambda: True,result=lambda: method(*args)))
    pilot.write_text(json.dumps(dict(event='task_started',source_ns=10))+'\n')
    probe.Observer.track(observer)
    assert observer.track_running is None and not rows
    pilot.write_text(pilot.read_text()+json.dumps(dict(event='task_finished',source_ns=100))+'\n')
    probe.Observer.track(observer)
    assert observer.track_running is not None and not rows
    probe.Observer.track(observer)
    assert len(rows)==1 and rows[0]['map_source_ns']==stamp and rows[0]['pose_source_ns']==pose_ns
    assert [event['kind'] for event in trace]==['tracking_job_dispatched','tracking_job_completed','tracking_lease_published']
    assert trace[1]['latest_native_ns']==stamp and trace[1]['path_points']==2
    assert trace[0]['reused_path_candidate'] is (not replan)
    assert rows[0]['native_resolution_m']==.1
    assert np.linalg.norm(np.asarray(rows[0]['target_ned_m'])-start)<=.16+1e-9
    observer.track_cache=(),(lambda *_: True)
    observer.track_path=()
    start=(.04,0.,3.)
    now+=100_000_000
    probe.Observer.track(observer)
    assert observer.track_running is None and len(rows)==1  # movement alone is not enough
    start=(.02,0.,3.)
    now+=200_000_000
    probe.Observer.track(observer)
    assert observer.track_running is None and len(rows)==1  # time alone is not enough
    start=(.04,0.,3.)
    probe.Observer.track(observer)
    assert observer.track_running is not None and len(rows)==1
    probe.Observer.track(observer)
    assert len(rows)==2 and rows[-1]['pose_ned_m']==list(start)
    observer.latest_native=None
    probe.Observer.track(observer)
    assert len(rows)==2
    assert ENDPOINTS==((.85,-.15,3.25),(2.40,1.10,3.25))


def live_inputs():
    stamp=1_000_000_000
    pose_stamp=stamp+600_000_000
    status=dict(feedback_source='svin2',truth_comparison=False,clock_map_id='test_epoch',
                time_status='valid',full_state_valid=True,horizontal_valid=True,
                reason='selected_source_admitted',frame_id=LOCAL_FRAMES[0],child_frame_id=LOCAL_FRAMES[1],
                source_ns=pose_stamp,sample_time_session_ns=pose_stamp)
    pose=LivePose(pose_stamp,LOCAL_FRAMES,(-.62,-.14,3.21),status)
    message=SimpleNamespace(data=array('b',[2,3,5]),resolution=.25,
                            header=SimpleNamespace(frame_id='stage3_map'))
    tr={stamp:tf((.02,.03,.05),.02),pose_stamp:tf((.02,.03,.05),.02)}
    return stamp,message,pose,tr


def test_actual_start_binds_map_payload_alignment_and_exact_local_pose():
    stamp,message,pose,tr=live_inputs()
    alignment=stable_alignment(tr,stamp)
    request,reason=live_request(pose.source_ns,stamp,message,alignment,tr,'test_epoch',pose,1_200_000_000)
    assert reason is None and request.start_ned_m==pose.position_ned_m!=ENDPOINTS[0]
    assert request.pose_source_ns==pose.source_ns
    assert request.map_key.clock_map_id=='test_epoch'
    assert len(request.map_key.revision.split(':'))==2

    changed=tr.copy()
    changed[stamp+200_000_000]=tf((.02,.03,.06),.02)
    assert live_request(pose.source_ns,stamp,message,alignment,changed,'test_epoch',pose,1_200_000_000)[1] == (
        'map_to_odom_changed_since_snapshot')
    assert live_request(pose.source_ns,stamp,message,alignment,{stamp:tr[stamp]},'test_epoch',pose,1_200_000_000)[1] == (
        'current_pose_tf_unbracketed')
    assert live_request(pose.source_ns,stamp,message,alignment,tr,'previous_epoch',pose,1_200_000_000)[1] == (
        'map_pose_epoch_mismatch')
    assert live_request(pose.source_ns+250_000_001,stamp,message,alignment,tr,'test_epoch',pose,1_200_000_000)[1] == (
        'pose_missing_or_stale')


def test_decode_uses_current_start_only_when_requested_and_preserves_map_convention(monkeypatch):
    stamp,message,pose,tr=live_inputs()
    alignment=stable_alignment(tr,stamp)
    request,_=live_request(pose.source_ns,stamp,message,alignment,tr,'test_epoch',pose,1_200_000_000)
    monkeypatch.setattr(probe.subprocess,'run',lambda *_args,**_kw: None)
    monkeypatch.setattr(probe,'check_native_file',lambda *_args: None)
    volume=Volume(np.full((36,36,36),FREE),(-3.,-4.,0.),.25,'local_ned')
    monkeypatch.setattr(probe,'load_leaves',lambda *_args: volume)
    task=(stamp,pose.source_ns,1,None)
    old=probe.decode_and_query(None,message,alignment,task)
    row=probe.decode_and_query(None,message,alignment,task,request)
    r,t=alignment[:2]
    actual_start=probe.FLIP*(r.apply(probe.FLIP*np.asarray(pose.position_ned_m))+t)
    assert np.allclose(row['three_d']['start_ned_m'],actual_start,rtol=0.,atol=1e-12)
    assert row['three_d']['all_segments_certified'] is True
    assert row['path_local_ned_m'][0]==list(pose.position_ned_m)
    assert row['query_start_pose_source_ns']==pose.source_ns
    assert row['authorized_for_control'] is False and row['published_commands'] is False
    assert 'frozen_local_ned_endpoints' not in row
    assert old['frozen_local_ned_endpoints']==ENDPOINTS and old['three_d']['start_ned_m']!=tuple(actual_start)


def test_tracking_skips_only_redundant_start_cell_center_with_certified_edge():
    volume=Volume(np.full((36,36,36),FREE),(-3.,-4.,0.),.1,'local_ned')
    a=(-.62,-1.34,1.21)
    center=volume.center(volume.index(a))
    b=(-.23,-1.43,1.60)
    c=(-.19,-1.21,1.66)
    cert=probe.CertifiedSpace(volume,.55)
    route=[a,center,b,c]
    assert probe.drop_start_voxel_center(route,cert)==[a,b,c]
    cert.edge_free=lambda start,end: (start,end)!=(a,b)
    assert probe.drop_start_voxel_center(route,cert)==route
    cert.edge_free=lambda *_: True
    assert probe.drop_start_voxel_center([a,b,c],cert)==[a,b,c]


def test_pose_dispatch_requires_exact_admission_and_runs_once_per_epoch_pair():
    calls=[]
    status=dict(clock_map_id='a',source_ns=7,feedback_source='svin2',truth_comparison=False,
                time_status='valid',full_state_valid=True,odometry_published=True)
    observer=SimpleNamespace(dispatch_pose=True,completed_task=None,latest_status=status,
                             routed_poses={6:None},dispatched_pose=None,track=lambda: calls.append(1))
    dispatch=probe.Observer.dispatch_ready_pose
    dispatch(observer)
    observer.completed_task=(1,2)
    dispatch(observer)
    observer.routed_poses[7]=object()
    status['full_state_valid']=False
    dispatch(observer)
    assert not calls
    status['full_state_valid']=True
    dispatch(observer)
    dispatch(observer)
    assert len(calls)==1
    status['clock_map_id']='b'
    dispatch(observer)
    assert len(calls)==2
