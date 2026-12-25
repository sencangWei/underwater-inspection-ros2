from pathlib import Path
import sys
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from local_passage import gate, TOPICS
from dwb_shadow.live import speed_limit


def test_braking_envelope_and_unknown():
    cells=np.zeros((40,40,40),dtype='i1')
    grid=dict(state=cells,measured=cells==0,log_odds=np.zeros_like(cells),
              origin=np.zeros(3),resolution=.1)
    pos=np.array([1.55]*3)
    def cap(speed=0.):
        return speed_limit(grid,pos,np.array([.05,0.]),np.array([speed,0.]))
    assert cap()==.05
    cells[8:13]=-1
    assert cap()==.05
    cells[21:]=-1
    assert 0<cap()<.05
    assert cap(.05)==0
    cells[19:]=-1
    assert cap()==0
    cells[:]=0
    cells[16,19,15]=1
    assert cap()==0


def test_dwb_never_falls_back_to_four_way_on_rejection():
    t=2_000_000_000
    corners={key:(t,None) for key in TOPICS}
    p=[0.,0.,0.]
    row=dict(start=p,goal=[.5,0.,0.],epoch='b',frame='sweep_shadow',stamp=t,
             steps=[[1,0]],dwb=dict(status='REJECT'))
    def assess():
        return gate(row,t,'b',p,0.,corners,yaw=0.)
    assert assess()=='DWB_REJECT'
    row['dwb']=dict(status='OK',tick=t,pos=p,v_ne=[.04,0.],cap=0.)
    assert assess()=='DWB_CLEARANCE'
    row['dwb']['cap']=.02
    assert assess()=='GO'
    row['dwb']['tick']=t-500_000_001
    assert assess()=='DWB_AGE'
    row['dwb']['tick']=t
    corners['front_port']=(t,.8)
    assert assess()=='CORNER_BLOCKED'
    corners['front_port']=(t,.3)
    assert assess()=='CORNER_BRAKE'


def test_declared_launch_is_bounded_and_cannot_clear_returns():
    cells=np.full((40,40,40),-1,'i1')
    grid=dict(state=cells,measured=cells==0,log_odds=np.zeros_like(cells),
              origin=np.zeros(3),resolution=.1)
    pos=np.array([1.55]*3)
    box=np.array([[-.75,-.85,-.65],[1.25,.85,.65]])+pos
    def limit(start):
        return speed_limit(grid,start,np.array([.05,0.]),np.zeros(2),box)
    assert limit(pos)==.05
    assert limit(pos+[.9,0.,0.])==0
    assert np.all(cells==-1)
    cells[19,15,15]=1
    assert limit(pos)==0


def test_native_probe_uses_live_frd_velocity_and_rotates_back(tmp_path):
    from dwb_shadow.live import LiveProbe
    import json
    binary=tmp_path/'probe'
    binary.write_text("""#!/usr/bin/env python3
import sys
msg=sys.stdin.readline().split()
assert msg[0]=='live_100' and msg[9:12]==['-0.04','0.02','-0.01']
print('RESULT live_100 OK 0.03 0.01 0 0.4',flush=True)
""")
    binary.chmod(0o700)
    pos=np.array([1.55]*3)
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,
              measured=state==0,log_odds=np.zeros_like(state))
    row=dict(epoch='a',stamp=100,start=pos.tolist(),goal=(pos+[.5,0,0]).tolist(),shift=[0,0,0],
             path=[pos.tolist(),(pos+[.1,0,0]).tolist()])
    probe=LiveProbe(tmp_path,binary)
    try:
        assert probe.query(grid,row)['status']=='NO_ODOM'
        odom=dict(epoch='a',tick=100,xyz=[1.55,-1.55,-1.55],yaw=.04,vel=[.02,.01])
        (tmp_path/'dwb_state.json').write_text(json.dumps(odom))
        result=probe.query(grid,row)
        assert result['status']=='OK' and not result['known_launch']
        assert np.allclose(result['v_ne'],[.0303759,-.00879232],atol=1e-6)
        assert result['cap']==.05
    finally:
        probe.proc.stdin.close()
        probe.proc.wait(timeout=2)
        probe.proc.stdout.close()


def test_terminal_control_is_comparison_only_and_preserves_veto():
    from dwb_shadow.live import terminal_velocity
    raw=np.array([.007,0])
    error=np.array([.1,.06])
    box=np.array([[-.75,-.85,-.65],[1.25,.85,.65]])
    assert terminal_velocity(raw,error,None) is raw
    assert terminal_velocity(raw,-error,box) is raw
    assert terminal_velocity(raw,3*error,box) is raw
    v=terminal_velocity(raw,error,box)
    assert np.isclose(np.linalg.norm(v),.05)
    assert np.isclose(v[1]/v[0],.6)


def test_hold_does_not_drive_backwards_on_small_speed_bias():
    from dwb_shadow.live import hold_velocity
    from local_passage_pilot import horizontal_force
    vel=np.array([.0117,-.0037])
    v=hold_velocity(np.array([.06,0.]))
    assert 0<v[0]<=.018
    assert horizontal_force(0.,vel,v,'AT_GOAL',True)[0]>0
    assert np.allclose(horizontal_force(0.,np.array([.01,0.]),hold_velocity(np.array([.01,0.])),
                                        'AT_GOAL',True),0)
    assert np.allclose(horizontal_force(0.,vel,v,'CORNER_BRAKE',True),-80*vel)


def test_sim_probe_needs_all_sectors_and_vetoes_single_hit():
    from dwb_shadow.live import exploration_speed
    state=np.full((32,32,32),-1,'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1)
    for k in ('hit_count','weak_hits','dense_frames','raw_sonar'):
        grid[k]=np.zeros_like(state)
    def check(travel=0.):
        return exploration_speed(grid,np.array([1.55]*3),np.zeros(2),np.array([.04,0.]),travel)
    assert not check()
    state[21:24,12:19,13:18]=0
    assert check()
    assert not check(.08)
    grid['hit_count'][19,15,15]=1
    assert not check()
    assert state[19,15,15]==-1


def test_face_range_uses_relative_points_and_rejects_mixed_returns():
    from dwb_shadow.live import face_range
    center=np.array([1.,2.,3.])
    pts=center+np.tile([2.4,0.,0.],(32,1))
    assert np.isclose(face_range(dict(center=center,xyz=pts)),2.4)
    assert face_range(dict(center=center,xyz=pts[:4])) is None
    pts[:12,0]+=.5
    assert face_range(dict(center=center,xyz=pts)) is None


def test_sections_count_unique_cells_not_duplicate_matches():
    from dwb_shadow.live import visible_sectors
    p=np.zeros(3)
    seg=(np.array([.3,-.06,0]),np.tile([2.,-.38,.2],(20,1)))
    one=visible_sectors([seg],p)
    assert one.sum()==4 and one[0,1]>0
    assert np.array_equal(one,visible_sectors([seg,seg],p))


def test_range_servo_uses_measured_progress_in_declared_box(tmp_path):
    import json
    from dwb_shadow.live import LiveProbe
    probe=LiveProbe.__new__(LiveProbe)
    probe.run=tmp_path
    probe.anchor=probe.face=None
    probe.launch=np.array([[-.75,-.85,-.65],[1.25,.85,.65]])
    probe.ranges=[]
    (tmp_path/'fls_cloud').mkdir()
    pos=np.array([1.55]*3)
    state=np.zeros((40,40,40),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,
              measured=state==0,log_odds=np.zeros_like(state))
    def query(t,d,x):
        xyz=pos+[x,0,0]
        row=dict(epoch='a',stamp=t,start=xyz.tolist(),goal=(pos+[.5,0,0]).tolist(),
                 shift=[0,0,0],path=[xyz.tolist()])
        np.savez(tmp_path/'fls_cloud'/f'{t}.npz',center=xyz,xyz=xyz+np.tile([d,0,0],(30,1)))
        (tmp_path/'dwb_state.json').write_text(json.dumps(dict(
            epoch='a',tick=t,xyz=(xyz*[1,-1,-1]).tolist(),yaw=0.,vel=[0.,0.])))
        return probe.query(grid,row)
    for i in range(41):
        out=query(i*250_000_000,2.8-i*.01,i*.012)
    assert out['servo'] and out['status']=='OK' and out['v_ne'][0]>0
    assert np.isclose(out['range_rate'],.04)
    assert query(10_250_000_000,1.7,.48)['status']=='PROFILE_JUMP'


def test_face_correction_only_along_x_and_restarts_after_gap():
    from dwb_shadow.face_track import FaceTrack
    tr=FaceTrack()
    def update(t,x,d,epoch='a'):
        body=np.array([x,.1,-2.5])
        center=body+[.24,0.,-.04]
        packet=dict(epoch=epoch,center=center,xyz=center+np.tile([d,0.,0.],(32,1)))
        return tr.update(t,epoch,body,packet)
    assert update(0,0.,2.5)
    assert update(250_000_000,.02,2.49)
    assert np.isclose(tr.offset,-.0055)
    assert update(2_000_000_000,.03,2.45)
    assert np.isclose(tr.offset,-.0055) and tr.restarts==1
    assert not update(2_250_000_000,.04,1.8)
    assert not update(2_500_000_000,.04,2.45)
    assert np.isclose(tr.offset,-.0055)


def test_rolling_probe_requires_fresh_stereo_and_total_budget(monkeypatch):
    from dwb_shadow import live
    monkeypatch.setattr(live,'visible_sectors',lambda *_:np.full((3,2),2))
    window=live.ProbeWindow()
    row=dict(stereo_stamp=10,frame_shift=[0,0,0])
    pos=np.zeros(3)
    assert window.check(row,pos,10,0,())[0]==0
    pos[0]=.03
    assert window.check(row,pos,100,.03,())[0]==.03
    assert window.check(row,pos,1_250_000_010,.03,()) is None
    row['stereo_stamp']=1_000_000_010
    assert window.check(row,pos,1_250_000_010,.03,())[0]==0
    assert window.check(row,pos,1_250_000_010,.16,()) is None
    monkeypatch.setattr(live,'visible_sectors',lambda *_:np.zeros((3,2)))
    assert window.check(row,pos,1_250_000_010,.03,()) is None


def test_clearance_veto_brakes_against_fresh_profile_motion():
    from local_passage_pilot import clearance_brake_velocity,horizontal_force
    t=1_000_000_000
    row=dict(epoch='b',face_lost=False,stamp=t,dwb=dict(tick=t,servo=True,
             known_launch=True,range_rate=.009))
    vel=np.array([-.011,.002])
    fb=clearance_brake_velocity(row,vel,t,'b')
    assert np.allclose(fb,[.009,.002])
    force=horizontal_force(0.,fb,np.array([.04,0]),'DWB_CLEARANCE',False)
    assert np.allclose(force,-80*fb)
    assert np.array_equal(clearance_brake_velocity(row,vel,t+500_000_001,'b'),vel)
    assert np.array_equal(clearance_brake_velocity(row,vel,t,'c'),vel)
    row['face_lost']=True
    assert np.array_equal(clearance_brake_velocity(row,vel,t,'b'),vel)


def test_only_distant_unconfirmed_optical_returns_can_slow_rolling_probe():
    from dwb_shadow.live import exploration_speed
    state=np.full((32,32,32),-1,'i1')
    state[21:24,12:19,13:18]=0
    grid=dict(state=state,origin=np.zeros(3),resolution=.1)
    for k in ('hit_count','weak_hits','dense_frames','raw_sonar'):
        grid[k]=np.zeros_like(state)
    def speed(rolling=True):
        return exploration_speed(grid,np.array([1.55]*3),np.zeros(2),
                                 np.array([.04,0.]),0.,rolling=rolling)
    assert speed()==.02
    grid['weak_hits'][24,15,15]=1
    assert speed()==.01 and speed(False)==0
    grid['dense_frames'][24,15,15]=15
    assert speed()==.01
    state[24,15,15]=1
    assert speed()==0
    state[24,15,15]=-1
    grid['raw_sonar'][24,15,15]=1
    assert speed()==0
    grid['raw_sonar'][24,15,15]=0
    grid['weak_hits'][20,15,15]=1
    assert speed()==0


def test_probe_budget_never_rearms_on_estimate_drift(monkeypatch):
    from dwb_shadow import live
    monkeypatch.setattr(live,'visible_sectors',lambda *_:np.full((3,2),3))
    window=live.ProbeWindow()
    row=dict(stereo_stamp=10,frame_shift=[0,0,0])
    assert window.check(row,np.zeros(3),10,.15,()) is None
    assert window.exhausted
    row['stereo_stamp']=20
    assert window.check(row,np.zeros(3),20,.10,()) is None


def test_budget_braking_uses_recent_continuous_face_only():
    from dwb_shadow.face_track import FaceTrack
    from local_passage_pilot import budget_brake_velocity
    tracker=FaceTrack()
    center=np.array([.24,0.,0.])
    def sample(t):
        d=2.+.02*t
        packet=dict(epoch='a',center=center,xyz=center+np.tile([d,0.,0.],(32,1)))
        assert tracker.update(int(t*1e9),'a',np.zeros(3),packet)
    sample(0)
    sample(.25)
    assert tracker.rate is None
    sample(.5)
    assert np.isclose(tracker.rate,-.02)
    t=500_000_000
    row=dict(stamp=t,epoch='a',face_lost=False,face_rate=tracker.rate,dwb=dict(status='BUDGET_END'))
    v=np.array([.015,.003])
    assert np.allclose(budget_brake_velocity(row,v,t,'a'),[-.02,.003])
    for now,epoch in [(t-1,'a'),(t+500_000_001,'a'),(t,'b')]:
        assert np.array_equal(budget_brake_velocity(row,v,now,epoch),v)
    for change in [dict(face_lost=True),dict(face_rate=.07),dict(face_rate=None),dict(dwb=dict(status='OK'))]:
        assert np.array_equal(budget_brake_velocity(row|change,v,t,'a'),v)
    sample(1.25)
    assert tracker.rate is None


def test_rotated_sweep_keeps_body_unknown_but_checks_motion_and_obstacles():
    from dwb_shadow.near_field import check_motion
    pos=np.full(3,1.5)
    state=np.zeros((32,32,32),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,
              measured=state==0,log_odds=np.zeros_like(state,dtype=float))
    def check(drift=(0.,0.)):
        return check_motion(grid,pos,[0.,-1.],drift,-np.pi/2,.01)
    # At a 90 degree right turn, the bow points down the map Y axis.
    state[15,13,15]=-1
    assert check()['reason']=='clear'
    assert state[15,13,15]==-1
    state[15,13,15]=1
    assert check()['reason']=='occupied'
    state[15,13,15]=0
    state[15,12,15]=-1
    assert check()['reason']=='unknown_margin'
    state[15,12,15]=0
    state[15,10,15]=-1
    assert check()['reason']=='unknown_new'
    state[15,10,15]=0
    state[15,19,15]=-1
    assert check()['reason']=='clear'
    assert check((0.,.008))['reason']=='unknown_new'
    state[15,19,15]=0
    grid['log_odds'][15,19,15]=2.
    assert check()['reason']=='occupied'


def test_near_field_rejects_map_edge_and_diagonal_collision():
    from dwb_shadow.near_field import check_motion
    state=np.zeros((40,40,40),'i1')
    grid=dict(state=state,origin=np.zeros(3),resolution=.1,
              measured=state==0,log_odds=np.zeros_like(state))
    pos=np.full(3,2.)
    def query(p,yaw):
        return check_motion(grid,p,[1.,1.],[0.,0.],yaw,.01)['reason']
    assert query([2,2,.3],0.)=='outside_grid'
    assert query([.2,2,2],0.)=='outside_grid'
    assert query(pos,float('nan'))=='invalid_motion'
    state[26,20,20]=1
    assert query(pos,0.)=='clear'
    assert query(pos,np.pi/4)=='occupied'


def test_corner_approach_is_relative_to_heading():
    now=2_000_000_000
    p=[0.,0.,0.]
    corners={key:(now,None) for key in TOPICS}
    corners['aft_port']=(now,.8)
    row=dict(start=p,goal=[.5,0.,0.],epoch='b',frame='sweep_shadow',stamp=now,
             dwb=dict(status='OK',tick=now,pos=p,v_ne=[.02,0.],cap=.02))
    assert gate(row,now,'b',p,0.,corners,yaw=0.)=='GO'
    assert gate(row,now,'b',p,0.,corners,yaw=.04)=='CORNER_BLOCKED'


def test_navigation_sightlines_are_shortened_and_exclude_invalid_depth():
    from dwb_shadow.live import stereo_sections
    packet=dict(rotation=[0,0,0,1],center=np.zeros(3),
                xyz=np.array([[0,0,2.],[0,0,.6],[0,0,6.],[np.nan,0,1.]]))
    args=(packet,.12,100.,np.zeros(3))
    assert all(not len(end) for _,end in stereo_sections(*args))
    rays=stereo_sections(*args,navigation=True)
    assert len(rays)==2
    for start,end in rays:
        assert end.shape==(1,3) and 0<end[0,2]<2.-.12-.85*4/100.


def test_renewal_requires_new_stereo_and_consistent_forward_range(monkeypatch):
    from dwb_shadow import live
    monkeypatch.setattr(live,'visible_sectors',lambda *args: np.full((3,2),2))
    window=live.ProbeWindow(renew=True)
    row=dict(frame_shift=[0.,0.,0.],epoch='a',face_restarts=0,
             face_lost=False,face_rate=.02)

    def check(t,x,d):
        row.update(stereo_stamp=t,stamp=t,face_distance=d)
        return window.check(row,np.array([x,0.,0.]),t,x,())

    assert check(1,0.,3.) and check(2,.01,2.99)
    assert check(2,.02,2.98) and window.credit==0.
    assert check(3,.03,2.98) and np.isclose(window.credit,.02)
    assert check(3,.04,2.96) and np.isclose(window.credit,.02)
    assert check(4,.07,2.99) is None and window.exhausted
    assert check(5,.08,2.92) is None


def test_renewal_blocks_gaps_and_never_exceeds_target(monkeypatch):
    from dwb_shadow import live
    monkeypatch.setattr(live,'visible_sectors',lambda *args: np.full((3,2),2))
    window=live.ProbeWindow(renew=True)
    row=dict(frame_shift=[0.,0.,0.],epoch='a',face_restarts=0,
             face_lost=False,face_rate=.02)
    for t in range(41):
        x=t*.01
        row.update(stereo_stamp=t,stamp=t,face_distance=3.-x)
        assert window.check(row,np.array([x,0.,0.]),t,x,())
    assert window.credit==.30
    row['face_restarts']=1
    assert window.check(row,np.array([.4,0.,0.]),40,.4,()) is None
    assert window.exhausted


def test_fixed_face_flow_corrects_only_lateral_drift_and_rejects_stale_range():
    from types import SimpleNamespace
    from dwb_shadow.face_flow import FaceFlow
    from scipy.spatial.transform import Rotation
    # Test fixture only. Two identical views, reported lateral position drifts.
    rotation=Rotation.from_matrix([[0,0,1],[-1,0,0],[0,-1,0]])
    rng=np.random.default_rng(18)
    packet=dict(gray=rng.integers(15,90,(300,400),dtype=np.uint8),
                intrinsics=(400.,400.,200.,150.),rotation=rotation.as_quat(),
                center=np.array([.3,.06,0]),body_xyz=np.zeros(3),epoch='one')
    face=SimpleNamespace(last=(1,'one',3.),lost=False,restarts=0)
    flow=FaceFlow()
    flow.update(packet,1,face)
    assert flow.support>=12
    packet['center'][1]+=.02
    packet['body_xyz'][1]+=.02
    flow.update(packet,300_000_001,face)
    assert flow.last==1 and flow.dy==0.
    face.last=(300_000_001,'two',3.)
    flow.update(packet,300_000_001,face)
    assert flow.last==1
    face.last=(300_000_001,'one',3.)
    flow.update(packet,300_000_001,face)
    assert flow.support>=12 and np.isclose(flow.dy,-.02,atol=.001)
    packet['gray'][:]=0
    face.last=(600_000_001,'one',3.)
    flow.update(packet,600_000_001,face)
    assert not flow.support and flow.last==300_000_001


def test_velocity_bias_uses_only_recent_fixed_epoch_and_signed_motion():
    from dwb_shadow.face_flow import VelocityBias
    estimator=VelocityBias()
    v=np.array([.023,-.005,0.,0.,0.,0.])
    for i in range(30):
        t=(10+i)*50_000_000
        row=dict(epoch='a',face_restarts=0,face_lost=False,stamp=t,flow_stamp=t,
                 flow_distance=3.-.01*t*1e-9,flow_y=-.002*t*1e-9)
        corrected=estimator.correct(t,'a',v,row)
    assert np.allclose(corrected[:2],[.01,.002])
    assert np.allclose(v[:2],[.023,-.005])
    assert np.array_equal(estimator.correct(t+50_000_000,'a',v,row|dict(face_lost=True)),v)
    assert np.array_equal(estimator.correct(t+100_000_000,'b',v,row),v)


def test_forward_probe_terminal_brake_requires_slow_speed_and_valid_sensors():
    from dwb_shadow.live import ProbeWindow
    window=ProbeWindow(renew=True, forward_only=True)
    assert window.limit(.42)==.02
    window.slow=True
    assert window.limit(.38)==.02 and window.limit(.42)==.01
    t=3_000_000_000
    p=[.45,0.,0.]
    corners={k:(t,None) for k in TOPICS}
    row=dict(start=p,goal=[.5,0.,0.],epoch='a',frame='sweep_shadow',stamp=t,flow_stamp=t,
             dwb=dict(status='OK',tick=t,pos=p,v_ne=[.008,0.],cap=.01,probe=True,expires=t+1))
    assert gate(row,t,'a',p,.008,corners,yaw=0.)=='BRAKE'
    assert gate(row,t,'a',p,.003,corners,yaw=0.)=='AT_GOAL'
    row['goal']=[.52,0.,0.]
    assert gate(row,t,'a',p,.003,corners,yaw=0.)=='GO'
    corners['front_port']=(t,.4)
    assert gate(row,t,'a',p,.003,corners,yaw=0.)=='CORNER_BRAKE'


def test_restart_requires_three_matches_without_changing_image_anchor():
    from types import SimpleNamespace
    from dwb_shadow.face_flow import FaceFlow
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_matrix([[0,0,1],[-1,0,0],[0,-1,0]])
    packet=dict(gray=np.random.default_rng(7).integers(15,90,(300,400),dtype=np.uint8),
                intrinsics=(400.,400.,200.,150.),rotation=rotation.as_quat(),
                center=np.array([.3,.06,0]),body_xyz=np.zeros(3),epoch='one')
    face=SimpleNamespace(last=(1,'one',3.),lost=False,restarts=0)
    flow=FaceFlow()
    flow.update(packet,1,face)
    anchor=flow.anchor
    face.restarts=1
    for i in range(3):
        stamp=2_000_000_000+i*500_000_000
        face.last=(stamp,'one',3.)
        flow.update(packet,stamp,face)
        assert flow.anchor is anchor
        assert flow.confirmed==('one',int(i==2))
    face.last=(4_000_000_000,'other',3.)
    flow.update(packet|dict(epoch='other'),4_000_000_000,face)
    assert flow.confirmed==('one',1) and flow.support==0


def test_face_scale_change_does_not_create_lateral_motion():
    import cv2
    from types import SimpleNamespace
    from dwb_shadow.face_flow import FaceFlow
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_matrix([[0,0,1],[-1,0,0],[0,-1,0]])
    image=np.random.default_rng(10).integers(15,90,(300,400),dtype=np.uint8)
    packet=dict(gray=image,intrinsics=(400.,400.,200.,150.),rotation=rotation.as_quat(),
                center=np.array([.3,.06,0]),body_xyz=np.zeros(3),epoch='one')
    face=SimpleNamespace(last=(1,'one',3.),lost=False,restarts=0)
    flow=FaceFlow()
    flow.update(packet,1,face)
    zoom=cv2.getRotationMatrix2D((200.,150.),0,1/.88)
    face.last=(500_000_001,'one',.3+2.7*.88)
    flow.update(packet|dict(gray=cv2.warpAffine(image,zoom,(400,300))),500_000_001,face)
    assert flow.support>=12 and abs(flow.dy)<.002


def test_single_voxel_route_preserves_the_metric_goal_and_blocked_veto():
    from dwb_shadow.live import same_cell_segment
    pos=np.array([.41,-.02,-2.46])
    row=dict(path=[[.45,-.05,-2.45]],goal=[.499,-.001,-2.499],blocked_endpoints=[False,False])
    assert same_cell_segment(row,pos)==[pos.tolist(),row['goal']]
    assert same_cell_segment(row|dict(path=[]),pos) is None
    assert same_cell_segment(row|dict(blocked_endpoints=[False,True]),pos) is None
    assert same_cell_segment(row|dict(goal=[.53,-.001,-2.499]),pos) is None
    assert same_cell_segment(row,np.array([.37,-.02,-2.46])) is None


def test_terminal_request_leaves_velocity_margin_without_changing_reserve():
    from dwb_shadow.live import ProbeWindow
    window = ProbeWindow(renew=True, forward_only=True)
    assert window.forward_request(.38, .02, .015) == .015
    assert window.forward_request(.39, .01, .015) == .006
    assert window.forward_request(.43, .01, .004) == .004
    assert window.forward_request(.43, .003, .01) == .003
    assert window.limit(.43) == .02
    window.slow = True
    assert window.limit(.43) == .01
    assert ProbeWindow().forward_request(.43, .02, .015) == .015


def test_probe_arrival_requires_continuous_fresh_stopped_samples():
    from local_passage_pilot import ProbeArrival
    arrival = ProbeArrival()
    def sample(i, reason='DWB_BUDGET_END', distance=.04, speed=.002, epoch='a'):
        return arrival.update(i*100_000_000, epoch, reason, distance, speed)
    assert sample(0, 'AT_GOAL') == 'SETTLING'
    assert sample(1, speed=.005) == 'NOT_SETTLED'
    for i in range(2,22):
        assert sample(i) == 'SETTLING'
    assert sample(22) == 'AT_GOAL'
    assert sample(23, 'CORNER_BRAKE') == 'NOT_SETTLED'
    assert sample(24, distance=.055) == 'NOT_SETTLED'
    assert sample(25, 'GO') == 'NOT_SETTLED'
    assert sample(26, 'MAP_AGE') == 'NOT_SETTLED'
    assert sample(27) == 'SETTLING'
    assert sample(48) == 'SETTLING'
    assert sample(49, epoch='b') == 'SETTLING'
    assert sample(68, epoch='b') == 'SETTLING'
    assert sample(69, speed=float('nan')) == 'NOT_SETTLED'


def test_face_gap_keeps_original_reference_and_waits_for_three_stereo_checks():
    from types import SimpleNamespace
    from dwb_shadow.face_track import FaceTrack
    tr = FaceTrack(verify_gap=True)
    def sonar(t, x, distance):
        body = np.array([x, 0., 0.])
        center = body + [.24, 0., 0.]
        packet = dict(epoch='a', center=center, xyz=center+np.tile([distance-.24, 0., 0.], (40, 1)))
        return tr.update(t, 'a', body, packet)
    def stereo(t, distance, support=40):
        flow = SimpleNamespace(confirmed=('a', tr.restarts), last=t, support=support, recovery=[])
        packet = dict(epoch='a', body_xyz=np.zeros(3), xyz=np.tile([distance, 0., 0.], (40, 1)))
        tr.observe_stereo(packet, t, flow)
    assert sonar(0, 0., 3.)
    stereo(0, 3.)
    assert not tr.map_ready(700_000_000)
    assert sonar(800_000_000, .06, 2.99)
    assert tr.reference == 3. and tr.pending
    for i in range(1, 16):
        t = 800_000_000+i*100_000_000
        assert sonar(t, .06, 2.99)
        assert not tr.map_ready(t)
        if i == 1:
            stereo(t, 2.99, support=0)
        elif i == 2:
            stereo(t, 2.94)  # Displacement disagrees by 5 cm.
            assert not tr.votes
        elif i in (5, 10, 15):
            stereo(t, 2.99)
    assert tr.map_ready(t) and abs(tr.offset+.05)<.0001
    assert not sonar(t+900_000_000, .06, 2.4)
    assert not tr.map_ready(t+900_000_000)


def test_unverified_gap_cannot_create_new_reference():
    from dwb_shadow.face_track import FaceTrack
    tr = FaceTrack(verify_gap=True)
    body = np.zeros(3)
    packet = dict(epoch='a', center=np.array([.24, 0., 0.]), xyz=np.tile([3., 0., 0.], (40, 1)))
    assert tr.update(0, 'a', body, packet)
    assert not tr.update(900_000_000, 'a', body, packet)
    assert tr.lost and not tr.map_ready(900_000_000)


def test_station_flow_renews_only_on_valid_match_without_resetting_offset():
    from types import SimpleNamespace
    from dwb_shadow.face_flow import FaceFlow
    from scipy.spatial.transform import Rotation
    rotation=Rotation.from_matrix([[0,0,1],[-1,0,0],[0,-1,0]])
    image=np.random.default_rng(18).integers(15,90,(300,400),dtype=np.uint8)
    packet=dict(gray=image,intrinsics=(400.,400.,200.,150.),rotation=rotation.as_quat(),
                center=np.array([.3,.06,0]),body_xyz=np.zeros(3),epoch='one')
    face=SimpleNamespace(last=None,lost=False,restarts=0)
    flow=FaceFlow(renew=True)
    for t in range(5):
        stamp=1+t*1_000_000_000
        face.last=(stamp,'one',3.)
        packet['center'][1]+=.004
        packet['body_xyz'][1]+=.004
        flow.update(packet,stamp,face)
        assert flow.last==stamp and np.isclose(flow.dy,-.004*t,atol=.001)
    assert flow.anchor_stamp==stamp
    previous=flow.anchor
    packet['gray']=np.zeros_like(image)
    face.last=(stamp+4_000_000_000,'one',3.)
    flow.update(packet,face.last[0],face)
    assert flow.anchor is previous and not flow.support
