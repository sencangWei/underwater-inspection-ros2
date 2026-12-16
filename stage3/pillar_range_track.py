"""Experimental translation observer for a commanded orbit of one vertical pier."""
import numpy as np
from scipy.optimize import least_squares


def vertical_return(points):
    if len(points)<20:
        return None
    xy=np.median(points[:,:2],axis=0)
    close=np.linalg.norm(points[:,:2]-xy,axis=1)<.045
    if close.sum()<max(20,.65*len(points)) or np.ptp(points[close,2])<.35:
        return None
    return np.median(points[close,:2],axis=0)


class PierTrack:
    """Freeze a landmark after the first broad arc. Never move past scans."""
    def __init__(self):
        self.arc=[]
        self.anchor=None
        self.shift=np.zeros(2)
        self.last=None
        self.updates=0

    def observe(self,stamp,points):
        if self.last is not None and stamp<=self.last:
            raise ValueError('out of order ping')
        self.last=stamp
        xy=vertical_return(points)
        if xy is None:
            return
        if self.anchor is None:
            self.arc.append(xy)
            if len(self.arc)<80 or len(self.arc)%8:
                return
            p=np.asarray(self.arc)
            a=np.c_[2*p,np.ones(len(p))]
            x,y,c=np.linalg.lstsq(a,np.sum(p*p,axis=1),rcond=None)[0]
            def error(v):
                return np.linalg.norm(p-v[:2],axis=1)-v[2]
            fit=least_squares(error,[x,y,np.sqrt(max(0,c+x*x+y*y))],loss='soft_l1',f_scale=.015)
            v=fit.x
            if not fit.success or not .2<v[2]<2 or np.percentile(abs(error(v)),90)>.04:
                return
            angle=np.arctan2(*(p-v[:2]).T)
            if len(np.unique(np.floor(angle*18/np.pi)))>=18:
                self.anchor=v
            return
        delta=xy+self.shift-self.anchor[:2]
        distance=np.linalg.norm(delta)
        innovation=distance-self.anchor[2]
        if abs(innovation)>.12 or distance<1e-6:
            return
        # A single vertical profile gives only the normal component.
        self.shift-=np.clip(.25*innovation,-.005,.005)*delta/distance
        self.updates+=1


class SweepObserver:
    """B0 sweep only. Keep accumulated translation on transfers between targets."""
    def __init__(self,wall=None,windows=None):
        self.windows=((105,371,"main"),(414,680,"side")) if windows is None else windows
        self.wall=wall
        self.key=None
        self.track=None
        self.base=np.zeros(2)
        self.shift=np.zeros(2)

    def predict(self,elapsed,stamp,points):
        prior=self.shift.copy()
        if self.wall is not None and 35<=elapsed<77:
            self.wall.observe(elapsed,stamp,vertical_return(points))
            self.shift=self.wall.shift.copy()
        key=next((key for lo,hi,key in self.windows if lo<=elapsed<hi),None)
        if key is not None:
            if key!=self.key:
                self.key=key
                self.base=prior
                self.track=PierTrack()
            self.track.observe(stamp,points)
            self.shift=self.base+self.track.shift
        return prior


class SweepClock:
    """Read only complete pilot events up to the stamp of the current ping."""
    def __init__(self,path):
        self.path=path
        self.offset=0
        self.start=None
        self.lost=None
        self.paused=0

    def elapsed(self,stamp):
        import json
        if not self.path.exists():
            return -1.
        with self.path.open('rb') as stream:
            stream.seek(self.offset)
            for line in stream:
                if not line.endswith(b'\n'):
                    break
                event=json.loads(line)
                tick=event.get('source_ns')
                kind=event.get('event')
                if kind in ('task_started','tracking_loss','tracking_resumed') and tick is not None:
                    if tick>stamp:
                        break
                    if kind=='task_started':
                        self.start=tick
                        self.paused=0
                        self.lost=None
                    elif kind=='tracking_loss':
                        self.lost=tick
                    else:
                        self.paused+=event['pause_ns']
                        self.lost=None
                self.offset+=len(line)
        return -1. if self.start is None else ((self.lost or stamp)-self.start-self.paused)/1e9
