"""Causal X correction for a fixed heading and a single static frontal surface."""
import numpy as np


def face_range(packet):
    """Short fixed-yaw B0 trial only. Reject split or sparse forward profiles."""
    d=packet['xyz']-packet['center']
    values=d[(abs(d[:,1])<.5)&(abs(d[:,2])<.6)&(d[:,0]>.3),0]
    if len(values)<15 or not np.isfinite(values).all() or np.ptp(np.percentile(values,[10,90]))>.06:
        return None
    return float(np.median(values))


class FaceTrack:
    """Estimate translation bias, never Y, heading or scale. Latch on loss."""
    def __init__(self, *, verify_gap=False):
        self.verify_gap=verify_gap
        self.pending=False
        self.pair=None
        self.votes=[]
        self.offset=0.
        self.reference=None
        self.last=None
        self.lost=False
        self.restarts=0
        self.ranges=[]

    @property
    def rate(self):
        """Forward speed from the last second of uninterrupted frontal ranges."""
        if self.lost or len(self.ranges)<3:
            return None
        last=self.ranges[-1][0]
        if last-self.ranges[0][0]<450_000_000:
            return None
        times=[(t-last)*1e-9 for t,_ in self.ranges]
        speed=-float(np.polyfit(times,[r for _,r in self.ranges],1)[0])
        return speed if abs(speed)<=.06 else None

    def update(self, stamp, epoch, body, packet):
        distance=face_range(packet)
        mount=packet['center']-body
        if (self.lost or not epoch or str(packet['epoch'])!=epoch or distance is None
                or not np.isfinite(mount).all() or abs(mount[1])>.014
                or abs(mount[0]-.24)>.01):
            self.lost=True
            return False
        relative=distance+mount[0]
        if self.last is not None:
            t,e,r=self.last
            dt=(stamp-t)*1e-9
            if e==epoch and dt>.6:
                if self.verify_gap:
                    # Preserve the original surface only as a hypothesis. The
                    # caller withholds all map writes until stereo validates it.
                    if (not self.pair or dt>2 or abs(relative-r)>.025+.06*dt
                            or stamp-self.pair[0]>2_850_000_000
                            or (not self.pending and t-self.pair[0]>850_000_000)):
                        self.lost=True
                        return False
                    self.pending=True
                    self.votes.clear()
                else:
                    self.reference=relative+body[0]+self.offset
                self.restarts+=1
                self.ranges.clear()
            elif e!=epoch or dt<=0 or abs(relative-r)>.025+.06*dt:
                self.lost=True
                return False
        observed=relative+body[0]
        if self.reference is None:
            self.reference=observed
        innovation=self.reference-observed-self.offset
        if abs(innovation)>.055:
            self.lost=True
            return False
        self.offset+=float(np.clip(.55*innovation,-.012,.012))
        self.last=stamp,epoch,relative
        self.ranges=[v for v in self.ranges if stamp-v[0]<=1_000_000_000]
        self.ranges.append((stamp,relative))
        return True

    def observe_stereo(self, packet, stamp, flow):
        """Check that independent stereo and sonar range changes agree across a gap."""
        if not self.verify_gap or self.lost or not self.last:
            return
        t,epoch,distance=self.last
        key=(epoch,self.restarts)
        confirmed=flow.confirmed==key and flow.last==stamp and flow.support>=12
        # FaceFlow records only matches passing its original-keyframe checks.
        matching=confirmed or (flow.recovery and flow.recovery[-1][:2]==(key,stamp))
        if (not matching or not 0<=stamp-t<=200_000_000 or str(packet['epoch'])!=epoch):
            self.votes.clear()
            return
        xyz=packet['xyz']-packet['body_xyz']
        x=xyz[(abs(xyz[:,1])<.35)&(abs(xyz[:,2])<.45),0]
        if len(x)<30 or not np.isfinite(x).all() or np.ptp(np.percentile(x,[10,90]))>.10:
            self.votes.clear()
            return
        stereo=float(np.median(x))
        if abs(stereo-distance)>.06:
            self.votes.clear()
            return
        if self.pending:
            _,prior_depth,prior_range=self.pair
            if abs((stereo-prior_depth)-(distance-prior_range))>.035:
                self.votes.clear()
                return
            if self.votes and not 0<stamp-self.votes[-1]<=850_000_000:
                self.votes.clear()
            self.votes.append(stamp)
            if not confirmed or len(self.votes)<3:
                return
            self.pending=False
            self.votes.clear()
        if confirmed:
            self.pair=(stamp,stereo,distance)

    def map_ready(self, stamp):
        return not self.verify_gap or (not self.pending and not self.lost and self.last is not None
                                       and 0<=stamp-self.last[0]<=600_000_000)

    def correct(self,event):
        stamp,channel,path,shift,body=event
        if channel==0 and body is not None:
            with np.load(path,allow_pickle=False) as packet:
                self.update(stamp,str(packet['epoch']),np.asarray(body)-shift,packet)
        dx=np.array([self.offset,0.,0.])
        return stamp,channel,path,shift+dx,None if body is None else np.asarray(body)+dx
