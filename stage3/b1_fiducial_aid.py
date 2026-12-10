"""Explicit B1 surveyed-tag stereo pose aid. Never reads simulated truth."""

import argparse
from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from stereo_rig import read_stereo_rig, rectified_projection


SOURCE = 'b1_surveyed_apriltag_stereo'
ODOMETRY = '/stage3/b1_fiducial/odometry'
QUALITY = '/stage3/b1_fiducial/quality'
PRESSURE = '/bluerov2/pressure'
IMU = '/bluerov2/imu'
STEREO = '/bluerov2/stereo'
AGE_NS = 120_000_000
MAX_REPROJECTION_PX = 2.
MAX_PROPAGATION_NS = 900_000_000
MAX_IMU_GAP_NS = 40_000_000
MAX_IMU_TAIL_NS = 25_000_000


@dataclass(frozen=True)
class Observation:
    position: np.ndarray
    rotation: Rotation
    covariance: np.ndarray
    rms_px: float
    ids: tuple[int, ...]


@dataclass(frozen=True)
class InertialSeed:
    stamp: int
    pose: Observation
    velocity_body: np.ndarray
    twist_covariance: np.ndarray


def propagate_imu(seed, stamp, imu):
    """Bounded propagation from one optical anchor over FRD raw IMU only."""
    if seed is None or not 0<stamp-seed.stamp<=MAX_PROPAGATION_NS:
        raise ValueError('fiducial_imu_anchor_expired')
    ticks=[t for t,_,_ in imu]
    if len(ticks)<2 or any(a>=b for a,b in zip(ticks,ticks[1:])):
        raise ValueError('fiducial_imu_time_regressed')
    left=bisect_right(ticks,seed.stamp)-1
    right=bisect_right(ticks,stamp)
    if (left<0 or right<=left or seed.stamp-ticks[left]>MAX_IMU_GAP_NS
            or stamp-ticks[right-1]>MAX_IMU_TAIL_NS):
        raise ValueError('fiducial_imu_missing_bracket')
    samples=imu[left:right]
    if any(b[0]-a[0]>MAX_IMU_GAP_NS for a,b in zip(samples,samples[1:])):
        raise ValueError('fiducial_imu_sample_gap')
    position=seed.pose.position.copy()
    rot=seed.pose.rotation
    velocity=rot.apply(seed.velocity_body)
    t=seed.stamp
    _,accel,gyro=samples[0]
    for tn,an,wn in [*samples[1:],(stamp,samples[-1][1],samples[-1][2])]:
        dt=(tn-t)*1e-9
        if dt:
            use_gyro=.5*(gyro+wn)
            use_f=.5*(accel+an)
            if (not np.isfinite((*use_f,*use_gyro)).all() or np.linalg.norm(use_gyro)>.65
                    or not 7.5<=np.linalg.norm(use_f)<=12.5):
                raise ValueError('fiducial_imu_motion_outside_envelope')
            acc=(rot*Rotation.from_rotvec(use_gyro*(.5*dt))).apply(use_f)+np.array((0.,0.,9.81))
            position+=velocity*dt+.5*acc*dt**2
            velocity+=acc*dt
            rot=rot*Rotation.from_rotvec(use_gyro*dt)
        t,accel,gyro=tn,an,wn
    if (np.linalg.norm(velocity[:2])>.55 or abs(velocity[2])>.25
            or np.max(abs(rot.as_euler('xyz')[:2]))>.17):
        raise ValueError('fiducial_imu_motion_outside_envelope')
    elapsed=(stamp-seed.stamp)*1e-9
    a_sigma2=(.06+.10*elapsed)**2+9.81**2*np.max(np.diag(seed.pose.covariance)[3:5])
    v_sigma2=np.max(np.diag(seed.twist_covariance)[:3])
    p_growth=v_sigma2*elapsed**2+.25*a_sigma2*elapsed**4
    o_growth=(.015*elapsed)**2
    cov=seed.pose.covariance+np.diag([p_growth]*3+[o_growth]*3)
    vcov=seed.twist_covariance+np.diag([a_sigma2*elapsed**2]*3+[.015**2]*3)
    if np.max(np.diag(cov)[:3])>.16**2 or np.max(np.diag(cov)[3:])>.15**2:
        raise ValueError('fiducial_imu_covariance_unusable')
    # Quality explicitly marks this position as propagated. No camera fit or
    # new fiducial coverage is claimed on the failed-image acquisition tick.
    obs=Observation(position,rot,cov,seed.pose.rms_px,())
    return obs,(rot.inv().apply(velocity),gyro,vcov)


def load_board(path):
    board = json.loads(path.read_text())
    if (board.get('schema')!='b1_apriltag_board_v1' or board.get('frame_id')!='fixture_ned'
            or board.get('dictionary')!='DICT_APRILTAG_36h11'):
        raise ValueError('expected the sealed B1 surveyed AprilTag36h11 board')
    known={}
    for key,points in board['corners_ned_m'].items():
        corners=np.asarray(points,float)
        if (not key.isdecimal() or key!=str(int(key)) or not 0<=int(key)<587
                or corners.shape!=(4,3) or not np.isfinite(corners).all()):
            raise ValueError('bad surveyed tag ID/corners')
        side=corners[1,1]-corners[0,1]
        delta=np.array(((0,0,0),(0,side,0),(0,side,side),(0,0,side)))
        if not .05<=side<=.35 or not np.allclose(corners,corners[0]+delta,atol=1e-6,rtol=0):
            raise ValueError('expected TL/TR/BR/BL metric square on the surveyed N-facing plane')
        known[int(key)]=corners
    if not known or np.ptp([a[0,0] for a in known.values()])>1e-6:
        raise ValueError('expected one surveyed plane')
    return known


def detect(gray, dictionary, params):
    corners,ids,_ = cv2.aruco.detectMarkers(gray,dictionary,parameters=params)
    result,duplicates={},set()
    if ids is None:
        return result
    for marker,c in zip(ids.ravel(),corners):
        marker=int(marker)
        c=np.asarray(c,dtype=float).reshape(4,2)
        if marker in result:
            duplicates.add(marker)
        if np.linalg.norm(c-np.roll(c,1,axis=0),axis=1).min()>=12.:
            result[marker]=c
    return {key:value for key,value in result.items() if key not in duplicates}


def solve_stereo(known, left, right, k, mount, baseline):
    """Use physically consistent tags, never dropping individual corner checks."""
    ids=tuple(sorted(known.keys() & left.keys() & right.keys()))
    if not ids:
        raise ValueError('no_common_surveyed_tags')
    # Refraction, clipping, or one misleading corner can collapse a whole
    # tag's stereo geometry. Don't let that tag veto other independent IDs.
    eligible=tuple(i for i in ids if np.isfinite(left[i]).all() and np.isfinite(right[i]).all()
                   and np.max(abs(left[i][:,1]-right[i][:,1]))<=2.5
                   and np.min(left[i][:,0]-right[i][:,0])>=6.)
    if not eligible:
        raise ValueError('stereo_corner_correspondence_inconsistent')
    try:
        return _solve_ids(eligible,known,left,right,k,mount,baseline)
    except (ValueError,cv2.error,np.linalg.LinAlgError) as rejected:
        if len(eligible)<3:
            raise rejected

    def score(candidate):
        ned_from_optical=candidate.rotation*mount.rotation
        optical_centre=candidate.position+candidate.rotation.apply(mount.position)
        ids,scores=[],[]
        for i in eligible:
            p=ned_from_optical.inv().apply(known[i]-optical_centre)
            if p[:,2].min()<=.12:
                continue
            l=p@k.T
            r=(p-np.array((baseline,0.,0.)))@k.T
            errors=np.r_[np.linalg.norm(l[:,:2]/l[:,2,None]-left[i],axis=1),
                         np.linalg.norm(r[:,:2]/r[:,2,None]-right[i],axis=1)]
            RMS=np.sqrt(np.mean(errors**2))
            if RMS<=MAX_REPROJECTION_PX and errors.max()<=4.:
                ids.append(i)
                scores.append(RMS)
        return tuple(ids),float(np.mean(scores)) if scores else float('inf')

    # Deterministic bounded consensus. Start from the eight largest co-visible
    # tags for conditioning, then refine only complete, agreeing stereo tags.
    priority=sorted(eligible,key=lambda i: (-min(
        np.linalg.norm(p[i]-np.roll(p[i],1,axis=0),axis=1).min() for p in (left,right)),i))
    candidates,seen=[],set()
    seeds=(eligible, *((i,) for i in priority[:8]))
    for ids in seeds:
        try:
            seed=_solve_ids(ids,known,left,right,k,mount,baseline,seed_only=True,
                            robust_seed=(ids==eligible))
            inliers,_=score(seed)
            if len(inliers)<2 or inliers in seen:
                continue
            seen.add(inliers)
            solved=_solve_ids(inliers,known,left,right,k,mount,baseline)
            refined,_=score(solved)
            if refined!=inliers and len(refined)>=len(inliers):
                solved=_solve_ids(refined,known,left,right,k,mount,baseline)
            candidates.append(solved)
        except (ValueError,cv2.error,np.linalg.LinAlgError):
            continue
    if not candidates:
        raise ValueError('fiducial_no_multi_tag_stereo_consensus')
    best,*alternatives=sorted(candidates,key=lambda c:(-len(c.ids),c.rms_px,c.ids))
    if any(len(other.ids)==len(best.ids) and other.rms_px<=best.rms_px+.12
           and (np.linalg.norm(other.position-best.position)>.08
                or (other.rotation.inv()*best.rotation).magnitude()>.08) for other in alternatives):
        raise ValueError('fiducial_competing_stereo_consensus')
    return best


def _solve_ids(ids,known,left,right,k,mount,baseline,*,seed_only=False,robust_seed=False):
    obj,l,r=(np.vstack([side[i] for i in ids]) for side in (known,left,right))
    centre=obj.mean(axis=0)
    x=obj-centre
    projection=np.c_[k,np.zeros(3)]
    offset=np.array((baseline,0.,0.))
    pr=np.c_[k,-k@offset]
    points=cv2.triangulatePoints(projection,pr,l.T,r.T).T
    if not np.isfinite(points).all() or np.min(abs(points[:,3]))<1e-10:
        raise ValueError('fiducial_stereo_triangulation_singular')
    y=points[:,:3]/points[:,3,None]
    yc=y.mean(axis=0)
    u,_,v=np.linalg.svd((y-yc).T@x)
    corr=np.diag((1.,1.,np.linalg.det(u@v)))
    rot=Rotation.from_matrix(u@corr@v)

    def error(parameters, *, jac=False):
        w,t=parameters[:3],parameters[3:]
        lp,jl=cv2.projectPoints(x,w,t,k,None)
        rp,jr=cv2.projectPoints(x,w,t-offset,k,None)
        return np.vstack((jl[:,:6],jr[:,:6])) if jac else np.r_[lp.reshape(-1,2)-l,rp.reshape(-1,2)-r].ravel()

    fit=least_squares(error,np.r_[rot.as_rotvec(),yc],jac=lambda p:error(p,jac=True),
                      loss='soft_l1' if robust_seed else 'linear',f_scale=.8,
                      max_nfev=24 if robust_seed else 12)
    w,t=fit.x[:3],fit.x[3:]
    err=error(fit.x).reshape(-1,2)
    rms=float(np.sqrt(np.mean(np.sum(err**2,axis=1))))
    optical_from_ned=Rotation.from_rotvec(w)
    if (not np.isfinite(fit.x).all()
            or (not robust_seed and (not fit.success or rms>MAX_REPROJECTION_PX
                                     or np.linalg.norm(err,axis=1).max()>4.))
            or np.min((optical_from_ned.apply(x)+t)[:,2])<=.12 or t[2]>5.):
        raise ValueError('fiducial_joint_reprojection_conflict')

    def body(parameters):
        ned_from_optical=Rotation.from_rotvec(parameters[:3]).inv()
        rotation=ned_from_optical*mount.rotation.inv()
        position=centre-ned_from_optical.apply(parameters[3:])-rotation.apply(mount.position)
        return position,rotation

    p,q=body(fit.x)
    if p[0]>=centre[0] or q.apply((1.,0.,0.))[0]<.3:
        raise ValueError('fiducial_solution_behind_board_or_backwards')
    # First-order metric uncertainty from both eyes. Add explicitly labelled
    # conservative floors for unmodelled scene and optical calibration error.
    _,s,v=np.linalg.svd(error(fit.x,jac=True),full_matrices=False)
    if s[-1]<=s[0]*1e-5:
        raise ValueError('fiducial_pose_jacobian_rank_deficient')
    jac=np.empty((6,6))
    for col in range(6):
        step=np.eye(6)[col]*1e-6
        a,aq=body(fit.x+step)
        b,bq=body(fit.x-step)
        jac[:,col]=np.r_[a-b,(aq*bq.inv()).as_rotvec()]/2e-6
    cp=(v.T*(max(.5,rms)/s)**2)@v
    cov=jac@cp@jac.T+np.diag(np.square((.012,.012,.012,.012,.012,.012)))
    if not seed_only and (np.max(np.diag(cov)[:3])>.06**2 or np.max(np.diag(cov)[3:])>.12**2):
        raise ValueError('fiducial_pose_covariance_unusable')
    return Observation(p,q,cov,rms,ids)


class CausalVelocity:
    def __init__(self):
        self.samples=deque(maxlen=8)

    def clear(self):
        self.samples.clear()

    def update(self, stamp, obs):
        if self.samples:
            gap=stamp-self.samples[-1][0]
            if gap<=0:
                raise ValueError('fiducial_source_time_regressed')
            if gap>170_000_000:
                self.clear()
        self.samples.append((stamp,obs))
        while stamp-self.samples[0][0]>440_000_000:
            self.samples.popleft()
        if len(self.samples)<3 or stamp-self.samples[0][0]<180_000_000:
            return None
        t=(np.asarray([n for n,_ in self.samples],dtype=np.int64)-stamp)*1e-9
        x=np.column_stack((np.ones(len(t)),t))
        y=np.array([np.r_[v.position,(obs.rotation.inv()*v.rotation).as_rotvec()] for _,v in self.samples])
        coeff,_,_,_=np.linalg.lstsq(x,y,rcond=None)
        residual=y-x@coeff
        if np.max(np.linalg.norm(residual[:,:3],axis=1))>.04:
            raise ValueError('fiducial_position_history_discontinuous')
        var=np.mean(np.square(residual),axis=0)
        uncertainty=np.mean([np.diag(v.covariance) for _,v in self.samples],axis=0)
        var=(var+uncertainty)/np.sum(np.square(t-t.mean()))
        r=obs.rotation.inv().as_matrix()
        cov=np.zeros((6,6))
        cov[:3,:3]=(r*var[:3])@r.T
        cov[3:,3:]=np.diag(var[3:])
        return obs.rotation.inv().apply(coeff[1,:3]),coeff[1,3:],cov


def image_gray(message):
    kinds={'rgb8':(3,cv2.COLOR_RGB2GRAY),'bgr8':(3,cv2.COLOR_BGR2GRAY),
           'rgba8':(4,cv2.COLOR_RGBA2GRAY),'bgra8':(4,cv2.COLOR_BGRA2GRAY),'mono8':(1,None)}
    if message.encoding not in kinds:
        raise ValueError('fiducial_camera_encoding_unsupported')
    n,convert=kinds[message.encoding]
    a=np.frombuffer(message.data,np.uint8)
    if message.step<message.width*n or a.size!=message.step*message.height:
        raise ValueError('fiducial_camera_payload_invalid')
    a=a.reshape(message.height,message.step)[:,:message.width*n]
    return a if convert is None else cv2.cvtColor(a.reshape(message.height,message.width,n),convert)


def main():
    from message_filters import Subscriber,TimeSynchronizer
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo,FluidPressure,Image,Imu
    from std_msgs.msg import String

    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--board',type=Path,required=True)
    p.add_argument('--scene',type=Path,required=True,help='sealed robot.scn mount')
    args,ros=p.parse_known_args()
    known=load_board(args.board)
    mounts,baseline=read_stereo_rig(args.scene)
    from xml.etree import ElementTree

    sensor=ElementTree.parse(args.scene).find(".//sensor[@name='imu'][@type='imu']")
    mount=sensor.find('origin') if sensor is not None else None
    if (mount is None or sensor.find("link[@name='base_link']") is None
            or any(len(w)!=3 or not np.allclose(w,0.,atol=1e-10,rtol=0.)
                   for w in (tuple(map(float,mount.get(k,'').split())) for k in ('xyz','rpy')))):
        p.error('B1 IMU propagation needs the colocated FRD IMU mount in the sealed robot scene')
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    params=cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    cv2.setNumThreads(1)

    def ns(s):
        return s.sec*1_000_000_000+s.nanosec

    def set_xyz(field,value):
        field.x,field.y,field.z=map(float,value)

    class FiducialAid(Node):
        def __init__(self):
            super().__init__('stage3_b1_fiducial_aid')
            self.odom=self.create_publisher(Odometry,ODOMETRY,16)
            self.quality=self.create_publisher(String,QUALITY,16)
            self.pressure=deque(maxlen=6)
            self.imu=deque(maxlen=110)
            self.seed=None
            self.motion=CausalVelocity()
            self.last_stamp=0
            self.create_subscription(FluidPressure,PRESSURE,self.read_pressure,qos_profile_sensor_data)
            self.create_subscription(Imu,IMU,self.read_imu,qos_profile_sensor_data)
            self.subscribers=[
                Subscriber(self,cls,f'{STEREO}/{eye}/{topic}',qos_profile=qos_profile_sensor_data)
                for eye in ('left','right') for cls,topic in ((Image,'image_color'),(CameraInfo,'camera_info'))]
            self.sync=TimeSynchronizer(self.subscribers,queue_size=6)
            self.sync.registerCallback(self.stereo)

        def read_pressure(self,message):
            stamp=ns(message.header.stamp)
            if (stamp>0 and message.header.frame_id=='bluerov2/pressure'
                    and np.isfinite(message.fluid_pressure) and message.fluid_pressure>0):
                self.pressure.append((stamp,message.fluid_pressure/(1031.*9.81),monotonic()))

        def read_imu(self,message):
            stamp=ns(message.header.stamp)
            if stamp<=0 or message.header.frame_id!='bluerov2/imu':
                return
            if self.imu and stamp<self.imu[-1][0]:
                self.imu.clear()
                self.motion.clear()
                self.seed=None
            if not self.imu or stamp>self.imu[-1][0]:
                read=lambda field:np.asarray((field.x,field.y,field.z))
                acc,gyro=read(message.linear_acceleration),read(message.angular_velocity)
                if np.isfinite((*acc,*gyro)).all():
                    self.imu.append((stamp,acc,gyro))

        def status(self,stamp,valid,reason,**data):
            covariance_source=data.pop('covariance_source','joint_tag_stereo_jacobian')
            self.quality.publish(String(data=json.dumps(dict(source_ns=stamp,horizontal_valid=valid,
                horizontal_axes_only=False,estimator_source=SOURCE,covariance_source=covariance_source,
                truth_comparison=False,reason=reason,**data),allow_nan=False)))

        def stereo(self,left,li,right,ri):
            stamp=ns(left.header.stamp)
            if stamp<=self.last_stamp:
                return
            self.last_stamp=stamp
            why='fiducial_invalid_sensor_contract'
            try:
                for eye,im,info in (('left',left,li),('right',right,ri)):
                    if (ns(im.header.stamp)!=stamp or ns(info.header.stamp)!=stamp
                            or im.header.frame_id!=f'bluerov2/camera_{eye}'
                            or im.header.frame_id!=info.header.frame_id
                            or (im.width,im.height)!=(1280,720) or (info.width,info.height)!=(1280,720)):
                        raise ValueError(why)
                    rectified_projection(info,eye,baseline)
                if not np.allclose(li.k,ri.k,rtol=0,atol=1e-8):
                    raise ValueError(why)
                depth=max((p for p in self.pressure if 0<=stamp-p[0]<=AGE_NS
                           and monotonic()-p[2]<=.5),default=None,key=lambda p:p[0])
                if depth is None:
                    raise ValueError('fiducial_bar30_not_ready')
            except (ValueError,cv2.error,np.linalg.LinAlgError) as error:
                self.motion.clear()
                self.seed=None
                self.status(stamp,False,str(error)[:180])
                return

            visual=None
            reason='fiducial_velocity_not_ready'
            try:
                l,r=(detect(image_gray(m),dictionary,params) for m in (left,right))
                obs=solve_stereo(known,l,r,np.asarray(li.k).reshape(3,3),mounts['left'],baseline)
                if abs(obs.position[2]-depth[1])>.10:
                    raise ValueError('fiducial_bar30_depth_disagrees')
                visual=obs
                kin=self.motion.update(stamp,obs)
            except (ValueError,cv2.error,np.linalg.LinAlgError) as error:
                reason=str(error)[:180]
                if reason=='fiducial_position_history_discontinuous':
                    self.motion.clear()
                    self.seed=None
                kin=None
            if kin is not None:
                v,w,cov=kin
                self.seed=InertialSeed(stamp,obs,v,cov)
                self.send(stamp,left,obs,kin,depth,propagated=False)
                return
            try:
                obs,kin=propagate_imu(self.seed,stamp,list(self.imu))
                if abs(obs.position[2]-depth[1])>.10:
                    raise ValueError('fiducial_imu_bar30_depth_disagrees')
                if visual is not None and (np.linalg.norm(visual.position-obs.position)>.10
                        or (visual.rotation.inv()*obs.rotation).magnitude()>.10):
                    self.seed=None
                    raise ValueError('fiducial_imu_camera_innovation_disagrees')
            except ValueError as error:
                self.status(stamp,False,reason,imu_reason=str(error))
                return
            self.send(stamp,left,obs,kin,depth,propagated=True,visual_reason=reason)

        def send(self,stamp,left,obs,kin,depth,*,propagated,visual_reason=None):
            v,w,cov=kin
            msg=Odometry()
            msg.header.stamp=left.header.stamp
            msg.header.frame_id,msg.child_frame_id='local_ned','bluerov2/base_link'
            set_xyz(msg.pose.pose.position,obs.position)
            q=msg.pose.pose.orientation
            q.x,q.y,q.z,q.w=map(float,obs.rotation.as_quat())
            set_xyz(msg.twist.twist.linear,v)
            set_xyz(msg.twist.twist.angular,w)
            msg.pose.covariance=list(obs.covariance.ravel())
            msg.twist.covariance=list(cov.ravel())
            self.odom.publish(msg)
            if propagated:
                self.status(stamp,True,'fiducial_imu_propagated_valid',tag_ids=(),visual_reason=visual_reason,
                            pressure_source_ns=depth[0],camera_anchor_source_ns=self.seed.stamp,
                            imu_propagation_ns=stamp-self.seed.stamp,
                            covariance_source='tag_anchor_with_bounded_imu_growth')
            else:
                self.status(stamp,True,'fiducial_stereo_admitted',tag_ids=obs.ids,rms_px=obs.rms_px,
                            pressure_source_ns=depth[0],seconds_velocity_history=(stamp-self.motion.samples[0][0])*1e-9)

    rclpy.init(args=ros)
    node=FiducialAid()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
