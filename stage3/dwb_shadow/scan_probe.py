"""Partial-visibility experiment for isolated B0 simulation, never a clearance certificate."""
import numpy as np
from rolling_motion import stopping_m, admissible_motion

SPEED = .01
MAX_SPEED = .02
BUDGET = .12
WINDOW_NS = 5_000_000_000


def evidence(grid, position, yaw):
    """Count distinct past voxels in the bow band and veto even tentative hits."""
    step = float(grid['resolution'])
    origin = grid['origin']-position
    # Crop before rotating into the current forward/port frame.
    lo = np.floor(([-1.2,-1.2,-.42]-origin)/step).astype(int)
    hi = np.floor(([1.2,1.2,.32]-origin)/step).astype(int)+1
    if np.any(lo<0) or np.any(hi>grid['state'].shape):
        return dict(valid=False)
    box = tuple(map(slice,lo,hi))
    state = grid['state'][box]
    x,y = np.indices(state.shape[:2])
    x = origin[0]+(lo[0]+x+.5)*step
    y = origin[1]+(lo[1]+y+.5)*step
    c,s = np.cos(yaw),np.sin(yaw)
    forward,port = x*c+y*s,y*c-x*s
    pad = .5*step*(abs(c)+abs(s))
    band = (forward>.5)&(forward<.9)&(abs(port)<.35)
    z = origin[2]+(lo[2]+np.arange(state.shape[2])+.5)*step
    visible = band[:,:,None] & (abs(z)<.22)
    free = (state==0)&visible
    nav = (grid['navigation_odds'][box]<0)&visible
    hit = (state==1)|(grid['hit_count'][box]>0)|(grid['weak_hits'][box]>0)
    # Allow 3.5 cm of position change plus heading uncertainty and braking.
    danger = (abs(port)<=.52+pad+.07)&(forward>=-.46-pad-.07)
    near = danger & (forward<=.46+pad+.07+stopping_m(MAX_SPEED)+.25*MAX_SPEED)
    return dict(valid=True,hits=int(hit[near].sum()),free=int(free.sum()),
                supported=int((free|nav).sum()))


class ScanProbe:
    """One bounded forward attempt after settling. Gaps never reset the budget."""
    def __init__(self):
        self.start = None
        self.done = False

    def decide(self,row,now,pose,velocity,target_yaw,corners):
        # Caller has already checked epoch, offset, four corner streams,
        # scan vetoes, depth and the original scan's motion bounds.
        if self.done:
            return 'PROBE_END'
        if self.start is not None:
            t,xy,epoch = self.start
            travel = np.linalg.norm(pose[:2]-xy)
            if (not 0<=now-t<WINDOW_NS or epoch!=row['epoch'] or
                    travel+stopping_m(MAX_SPEED)+.25*MAX_SPEED>=BUDGET):
                self.done = True
                return 'PROBE_END'
        if (not admissible_motion(pose[3:],velocity) or abs(pose[5]-target_yaw)>.08
                or abs(pose[5]+row['scan_yaw'])>.04 or np.linalg.norm(velocity[:2])>MAX_SPEED):
            return 'PROBE_SETTLE'
        if not 0<=now-row['stamp']<=500_000_000 or not 0<=now-row['stereo_stamp']<1_250_000_000:
            return 'PROBE_AGE'
        if any(r is not None and r<=.49+stopping_m(MAX_SPEED)+.30 for _,r in corners.values()):
            return 'PROBE_CORNER'
        evidence_row = row['probe_evidence']
        if not evidence_row['valid'] or evidence_row['hits']:
            return 'PROBE_HIT'
        sectors = np.asarray(row['navigation_sectors'])
        if (sectors.shape!=(3,2) or not (sectors>=2).all()
                or evidence_row['free']<12 or evidence_row['supported']<24):
            return 'PROBE_VISIBILITY'
        if self.start is None:
            self.start = (now,pose[:2].copy(),row['epoch'])
        return 'GO'


class TerminalBrake:
    """Bound the low-speed braking impulse in the isolated zero-current trial."""
    def __init__(self):
        from rolling_motion import DRIVE_ACCEL_MPS2, DRIVE_LIMIT_N
        # Momentum scale for one 1 cm/s step, based on the existing B0 model.
        # This caps effort, not travel. No thrust reversal from a stale integral.
        self.remaining = SPEED*DRIVE_LIMIT_N/DRIVE_ACCEL_MPS2

    def apply(self, force, velocity, dt):
        # Only after the terminal latch. Higher speed or invalid samples
        # retain the normal brake, as do all sensor and obstacle vetoes.
        if not 0 < dt <= .1 or not np.linalg.norm(velocity)<=.03:
            return force
        impulse = float(np.linalg.norm(force))*dt
        if impulse<=0:
            return force
        used = min(self.remaining,impulse)
        self.remaining -= used
        return force*(used/impulse)
