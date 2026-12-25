from dataclasses import replace
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from b1_fiducial_aid import (
    CausalVelocity,InertialSeed,Observation,detect,load_board,propagate_imu,solve_stereo,
)
from stereo_rig import Mount

K=np.array(((834.,0.,639.5),(0.,834.,359.5),(0.,0.,1.)))
BODY_FROM_OPTICAL=Rotation.from_euler('xyz',(np.pi/2,0.,np.pi/2))
LEFT=Mount((.30,-.06,0.),BODY_FROM_OPTICAL)
RIGHT=Mount((.30,.06,0.),BODY_FROM_OPTICAL)
BOARD={
    0:np.array(((3.03,.04,2.45),(3.03,.14,2.45),(3.03,.14,2.55),(3.03,.04,2.55))),
    3:np.array(((3.03,.23,2.43),(3.03,.35,2.43),(3.03,.35,2.55),(3.03,.23,2.55))),
    5:np.array(((3.03,-.94,2.16),(3.03,-.72,2.16),(3.03,-.72,2.38),(3.03,-.94,2.38))),
}


def project(body_position, body_rotation, mount, ids):
    cam_rotation=body_rotation*mount.rotation
    centre=body_position+body_rotation.apply(mount.position)
    def corners(points):
        q=cam_rotation.inv().apply(points-centre)@K.T
        return q[:,:2]/q[:,2,None]
    return {i:corners(BOARD[i]) for i in ids}


@pytest.mark.parametrize('position,attitude,ids',[
    ((.03,.03,2.49),(.005,.008,.02),(0,3,5)),
    ((2.33,.12,2.5),(.004,-.015,-.025),(0,3)),
    ((2.33,.12,2.5),(0.,0.,0.),(0,)),
])
def test_two_eye_solver_recovers_metric_frd_pose(position,attitude,ids):
    rot=Rotation.from_euler('xyz',attitude)
    l,r=(project(np.array(position),rot,m,ids) for m in (LEFT,RIGHT))
    observed=solve_stereo(BOARD,l,r,K,LEFT,.12)
    assert observed.position==pytest.approx(position,abs=1e-7)
    assert (rot.inv()*observed.rotation).magnitude()<1e-6
    assert observed.rms_px<1e-7 and observed.ids==ids
    assert np.linalg.eigvalsh(observed.covariance).min()>0


def test_swapped_and_shifted_images_do_not_return_a_pose():
    rot=Rotation.identity()
    l,r=(project(np.array([0.,0.,2.5]),rot,m,(3,5)) for m in (LEFT,RIGHT))
    with pytest.raises(ValueError,match='stereo_corner'):
        solve_stereo(BOARD,r,l,K,LEFT,.12)
    with pytest.raises(ValueError,match='stereo_corner'):
        solve_stereo(BOARD,l,{i:p+[0.,5.] for i,p in r.items()},K,LEFT,.12)
    with pytest.raises(ValueError,match='no_common'):
        solve_stereo(BOARD,{3:l[3]},{5:r[5]},K,LEFT,.12)


@pytest.mark.parametrize('damage',['vertical','coherent_stereo_translation'])
def test_bad_tag_is_excluded_as_a_block_when_two_ids_agree(damage):
    origin=np.array((.10,.06,2.49))
    rot=Rotation.from_euler('xyz',(.012,-.015,.024))
    l,r=(project(origin,rot,m,(0,3,5)) for m in (LEFT,RIGHT))
    if damage=='vertical':
        r[0]+=np.array((0.,6.))
    else:
        l[0]+=np.array((19.,0.))
        r[0]+=np.array((19.,0.))
    result=solve_stereo(BOARD,l,r,K,LEFT,.12)
    assert result.ids==(3,5)
    assert result.position==pytest.approx(origin,abs=1e-7)
    assert result.rms_px<1e-7


def test_velocity_uses_own_source_stamps_and_clears_after_gap():
    rot=Rotation.from_euler('z',.22)
    p=np.array((.1,.05,2.5))
    v=np.array((.082,-.053,0.))
    l,r=(project(p,rot,m,(3,5)) for m in (LEFT,RIGHT))
    sample=solve_stereo(BOARD,l,r,K,LEFT,.12)
    est=CausalVelocity()
    epoch=19868326290000000
    assert est.update(epoch,sample) is None
    assert est.update(epoch+100_000_000,replace(sample,position=p+.1*v)) is None
    v_body,w,cov=est.update(epoch+200_000_000,replace(sample,position=p+.2*v))
    assert v_body==pytest.approx(rot.inv().apply(v),abs=1e-7)
    assert w==pytest.approx((0.,0.,0.),abs=1e-7)
    assert np.linalg.eigvalsh(cov).min()>0
    assert est.update(epoch+500_000_000,sample) is None
    with pytest.raises(ValueError,match='regressed'):
        est.update(epoch+450_000_000,sample)


def test_metric_stereo_state_passes_fusion_router_without_truth(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/'stage2'))
    from feedback_contract import FeedbackContract,RawOdom,RawPressure

    pos=np.array([.015,.01,2.49])
    rot=Rotation.from_euler('xyz',(.008,-.011,.024))
    l,r=(project(pos,rot,m,(0,3,5)) for m in (LEFT,RIGHT))
    obs=solve_stereo(BOARD,l,r,K,LEFT,.12)
    stamp=5_000_000_000
    raw=RawOdom(stamp,'local_ned','bluerov2/base_link',tuple(obs.position),
                tuple(obs.rotation.as_quat()),(.031,-.022,0.),(0.,0.,0.),
                tuple(obs.covariance.ravel()),tuple(np.diag([.01]*6).ravel()))
    route=FeedbackContract('fusion',session_id='b1tag')
    for j in (2,1,0):
        route.observe_clock(stamp-j*10_000_000,stamp-j*10_000_000)
    assert route.observe_pressure(RawPressure(stamp,'bluerov2/pressure',1031.*9.81*pos[2],400.),stamp)
    assert not route.observe_odom('truth',raw,stamp)
    assert route.observe_odom('fusion',raw,stamp)
    assert route.observe_status('fusion',dict(source_ns=stamp,horizontal_valid=True,
                                            estimator_source='b1_surveyed_apriltag_stereo'),stamp)
    selected=route.evaluate(stamp)
    assert selected.status['feedback_source']=='fusion'
    assert selected.status['truth_comparison'] is False
    assert selected.status['full_state_valid'] and selected.status['depth_valid']
    assert selected.odometry.stamp_ns==stamp
    assert selected.odometry.linear_velocity==raw.linear_velocity


def test_bounded_imu_uses_raw_frd_gravity_and_never_future_sample():
    t=19_868_326_290_000_000
    p=np.array((.20,.08,2.50))
    q=Rotation.from_euler('xyz',(.008,-.014,.18))
    pose=Observation(p,q,np.diag([.01**2]*6),.8,(3,5))
    inertial_v=np.array((.03,.07,0.))
    seed=InertialSeed(t,pose,q.inv().apply(inertial_v),np.diag([.03**2]*6))
    acc=np.array((.008,.16,.012))
    raw_force=q.inv().apply(acc-np.array((0.,0.,9.81)))
    imu=[(t+i*20_000_000,raw_force,np.zeros(3)) for i in range(-1,51)]
    end=t+800_000_000
    # A future sample with impossible motion must not affect the returned pose.
    bad_i=next(i for i,r in enumerate(imu) if r[0]>end)
    imu[bad_i]=(imu[bad_i][0],np.array((9.,9.,9.)),np.ones(3))
    pred,(velocity,gyro,cov)=propagate_imu(seed,end,imu)
    assert pred.position==pytest.approx(p+.8*inertial_v+.5*.8**2*acc,abs=1e-8)
    assert q.apply(velocity)==pytest.approx(inertial_v+.8*acc,abs=1e-8)
    assert gyro==pytest.approx((0.,0.,0.))
    assert np.all(np.diag(pred.covariance)>np.diag(pose.covariance))
    assert np.all(np.diag(cov)>np.diag(seed.twist_covariance))
    assert pred.ids==()
    with pytest.raises(ValueError,match='anchor_expired'):
        propagate_imu(seed,t+910_000_000,imu)
    with pytest.raises(ValueError,match='sample_gap'):
        propagate_imu(seed,end,imu[:6]+imu[9:])
    with pytest.raises(ValueError,match='missing_bracket'):
        propagate_imu(seed,end,imu[:29])


def test_marker_detection_and_survey_contract(tmp_path):
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img=np.full((240,240),220,np.uint8)
    img[70:166,70:166]=cv2.aruco.drawMarker(dictionary,5,96)
    assert set(detect(img,dictionary,cv2.aruco.DetectorParameters_create()))=={5}
    path=tmp_path/'b1-tag-board.json'
    data=dict(schema='b1_apriltag_board_v1',dictionary='DICT_APRILTAG_36h11',frame_id='fixture_ned',
              corners_ned_m={i:v.tolist() for i,v in BOARD.items()})
    path.write_text(json.dumps(data))
    assert set(load_board(path))=={0,3,5}
    data['corners_ned_m'][0]=list(reversed(data['corners_ned_m'][0]))
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='TL/TR/BR/BL'):
        load_board(path)
