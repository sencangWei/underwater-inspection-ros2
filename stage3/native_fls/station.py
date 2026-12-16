"""B0 fixed-heading brake observer. Never feeds the map or the estimator."""
import numpy as np
from dwb_shadow.face_track import FaceTrack
from dwb_shadow.face_flow import FaceFlow


class StationObserver:
    def __init__(self):
        self.face=FaceTrack()
        self.flow=FaceFlow(renew=True)
        self.previous=None
        self.lateral=None

    def update(self,tick,channel,packet):
        body=packet['body_xyz']
        if not channel:
            if body[0]>=1.65 and abs(packet['forward'][1])<.04:
                self.face.update(tick,str(packet['epoch']),body,packet)
            return
        if 'gray' not in packet or not self.face.last:
            return
        self.flow.update(packet,tick,self.face)
        if self.flow.last!=tick or self.flow.support<12:
            return
        y=-float(body[1]+self.flow.dy)
        self.lateral=None
        if self.previous:
            stamp,last=self.previous
            dt=(tick-stamp)*1e-9
            if .8<=dt<=1.3 and abs(y-last)<=.04*dt:
                self.lateral=(tick,y,(y-last)/dt)
        self.previous=tick,y

    def read(self,tick):
        data=np.full(5,np.nan)
        if self.face.lost or self.face.restarts or not self.face.last or self.face.last[0]!=tick:
            return data
        if self.face.rate is not None:
            data[:2]=[-self.face.last[2],self.face.rate]
        if self.lateral:
            stamp,y,rate=self.lateral
            data[2:]=[stamp,y,rate]
        return data


class StationBrake:
    """Latch a local reference once on transition from motion to braking."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.key=None
        self.anchor=np.full(2,np.nan)

    def apply(self,now,epoch,grid,pose,velocity,force):
        if (not epoch or str(grid['epoch'])!=epoch or not 0<=now-int(grid['stamp'])<=500_000_000
                or abs(pose[5])>.04 or np.linalg.norm(velocity[:2])>.03):
            return 'fallback'
        if self.key!=epoch:
            self.reset()
            self.key=epoch
        x,vx,stamp,y,vy=grid['station']
        mode=''
        for i,(value,rate) in enumerate(((x,vx),(y,vy))):
            if not np.isfinite([value,rate]).all() or abs(rate)>.03:
                continue
            if i and not 0<=now-stamp<=1_250_000_000:
                continue
            if np.isnan(self.anchor[i]):
                self.anchor[i]=value
            error=value-self.anchor[i]
            if abs(error)>.035:
                continue
            # Optical velocity is averaged over a second. Keep fast damping
            # during deceleration and use the surface observation near rest.
            if i and abs(velocity[i])>.005:
                continue
            force[i]=np.clip(-80*rate-18*error,-1.5,1.5)
            mode+='xy'[i]
        return mode or 'fallback'
