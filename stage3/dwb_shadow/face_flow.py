"""B0 fixed heading only. Track the central face with a left-eye keyframe."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def lateral(points, k, rotation, mount, distance):
    fx,fy,cx,cy=k
    uv=(points.reshape(-1,2)-[cx,cy])/[fx,fy]
    rays=rotation.apply(np.column_stack((uv,np.ones(len(uv)))))
    return mount[1]+(distance-mount[0])*rays[:,1]/rays[:,0]


class FaceFlow:
    def __init__(self, *, renew=False):
        self.renew=renew
        self.anchor_stamp=None
        self.anchor=None
        self.dy=0.
        self.last=None
        self.support=0
        self.confirmed=None
        self.recovery=[]

    def _anchor(self, image, key, stamp, k, rotation, mount, distance, body_y):
        h,w=image.shape
        mask=np.zeros_like(image)
        mask[h//2-110:h//2+110,w//2-95:w//2+95]=255
        points=cv2.goodFeaturesToTrack(image,160,.01,6,mask=mask)
        if points is None or len(points)<12:
            return
        y=lateral(points,k,rotation,mount,distance)
        self.anchor=(key,image,points,y+body_y+self.dy,distance-mount[0])
        self.anchor_stamp=stamp
        return len(points)

    def update(self, packet, stamp, face):
        self.support=0
        if not face.last or face.lost:
            return
        t,epoch,distance=face.last
        if str(packet['epoch'])!=epoch or not 0<=stamp-t<=200_000_000:
            return
        key=(epoch,face.restarts)
        image=packet['gray']
        # Limit bright moving specks before corner selection and tracking.
        ceiling=cv2.add(cv2.medianBlur(image,13),8)
        image=cv2.GaussianBlur(cv2.min(image,ceiling),(5,5),1)
        k=packet['intrinsics']
        mount=packet['center']-packet['body_xyz']
        rotation=Rotation.from_quat(packet['rotation'])
        if not self.anchor:
            count=self._anchor(image,key,stamp,k,rotation,mount,distance,packet['body_xyz'][1])
            if not count:
                return
            self.confirmed=key
            self.support=count
            self.last=stamp
            return
        if self.anchor[0][0]!=epoch or stamp<=self.last:
            return
        _,first,points,reference,depth=self.anchor
        scale=(distance-mount[0])/depth
        if not .75<=scale<=1.25:
            return
        principal=np.asarray(k[2:],dtype=np.float32)
        transform=cv2.getRotationMatrix2D(tuple(map(float,principal)),0,scale)
        source=image
        image=cv2.warpAffine(image,transform,(image.shape[1],image.shape[0]))
        current,ok,_=cv2.calcOpticalFlowPyrLK(first,image,points,None,winSize=(45,45),maxLevel=2)
        back,reverse,_=cv2.calcOpticalFlowPyrLK(image,first,current,None,winSize=(45,45),maxLevel=2)
        valid=(ok.ravel()>0)&(reverse.ravel()>0)&(np.linalg.norm((points-back)[:,0],axis=1)<.8)
        current=(current-principal)/scale+principal
        offset=reference-lateral(current,k,rotation,mount,distance)-packet['body_xyz'][1]
        if valid.sum()<12:
            return
        keep=valid & (abs(offset-np.median(offset[valid]))<.015)
        if keep.sum()<max(12,.6*valid.sum()) or np.ptp(points[keep,0,0])<45:
            return
        dy=float(np.median(offset[keep]))
        if not np.isfinite(dy) or abs(dy-self.dy)>.035:
            return
        if key!=self.confirmed:
            # Do not replace the original keyframe across a sonar interruption.
            # Require three fresh, consistent matches to that same surface.
            if self.recovery:
                previous,when,prior=self.recovery[-1]
                if previous!=key or stamp-when>850_000_000 or abs(prior-dy)>.025:
                    self.recovery.clear()
            self.recovery.append((key,stamp,dy))
            if len(self.recovery)<3:
                return
            self.confirmed=key
            self.recovery.clear()
        self.dy=dy
        self.last=stamp
        self.support=int(keep.sum())
        # Station holding only. Renew after an accepted match, carrying dy
        # forward. A failed feature selection leaves the old anchor intact.
        if self.renew and stamp-self.anchor_stamp>=3_500_000_000 and not face.restarts:
            self._anchor(source,key,stamp,k,rotation,mount,distance,packet['body_xyz'][1])


class VelocityBias:
    """Pair integrated pilot velocity with measured forward/lateral displacement."""
    def __init__(self):
        from collections import deque
        self.samples=deque()
        self.points=deque()
        self.key=None
        self.bias=np.zeros(2)

    def correct(self, now, epoch, velocity, row):
        key=(epoch,row['face_restarts'])
        if (key!=self.key or (self.samples and not 0<now-self.samples[-1][0]<=100_000_000)):
            self.samples.clear()
            self.points.clear()
            self.bias[:]=0.
            self.key=key
        self.samples.append((now,velocity[:2].copy()))
        while now-self.samples[0][0]>4_000_000_000:
            self.samples.popleft()
        stamp=row['flow_stamp']
        if (not epoch or row['epoch']!=epoch or row['face_lost'] or not stamp
                or not 0<=now-stamp<=1_250_000_000 or not 0<=now-row['stamp']<=500_000_000):
            return velocity
        if not self.points or stamp>self.points[-1][0]:
            # sweep_shadow +Y is left. Body +Y is right on this fixed heading.
            self.points.append((stamp,np.array([-row['flow_distance'],-row['flow_y']])))
            while stamp-self.points[0][0]>2_500_000_000:
                self.points.popleft()
            t0,p0=self.points[0]
            if stamp-t0>=1_000_000_000 and self.samples[0][0]<=t0:
                samples=[v for t,v in self.samples if t0<=t<=stamp]
                measured=(self.points[-1][1]-p0)/((stamp-t0)*1e-9)
                if np.isfinite(measured).all() and np.linalg.norm(measured)<.06:
                    self.bias=np.clip(np.mean(samples,axis=0)-measured,-.02,.02)
        result=velocity.copy()
        result[:2]-=self.bias
        return result
