"""Causal B0 occupancy experiment. No reference geometry or control outputs."""
from collections import Counter
import numpy as np
from scipy.ndimage import convolve, maximum_filter, label
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from guarded_stereo_rays import (STEP_M, DEPTH_LIMIT_M, MIN_VIEW_SHIFT_M,
                                 MIN_VIEW_TIME_NS, free_depth, navigation_depth, reserve_voxel_end)


def stereo_support(xyz, z, *, check_isolation=False, connected=None):
    """Check a local depth patch in a single stride-6 stereo cloud."""
    if len(xyz)<9:
        return np.zeros(len(xyz),bool)
    tree=cKDTree(xyz)
    distance,index=tree.query(xyz,k=9)
    radius = .01 + .035*z
    keep=((distance[:,-1]<=radius)
          & (np.std(z[index],axis=1)<=.01+.012*z))
    if check_isolation:
        # At stride six a tiny isolated patch can still meet the nine-point
        # threshold. Test physical extent, independent of its sample count.
        compact=keep & (distance[:,-1]<.025)
        if compact.any():
            core=tree.query_ball_point(xyz[compact],.025,return_length=True)
            # A separate island beyond the depth patch radius cannot extend it.
            support=tree.query_ball_point(xyz[compact],np.minimum(radius[compact],.09),return_length=True)
            keep[compact]=support>core
        if connected is not None:
            # Only flag near, isolated patches. Sparse sampling of a larger
            # surface can leave holes in the projected pixel mask.
            suspect = keep & ~connected & (2*radius <= .09)
            if suspect.any():
                inner = tree.query_ball_point(xyz[suspect],radius[suspect],return_length=True)
                outer = tree.query_ball_point(xyz[suspect],.09,return_length=True)
                keep[suspect] = outer > inner
    return keep


def connected_samples(hits, center, quat, z, intrinsics):
    # live_pillar_cloud samples every sixth pixel. Measure image support
    # independently from three-dimensional surface continuity.
    optical = (hits-center) @ Rotation.from_quat(quat).as_matrix()
    uv = optical[:,:2] / z[:,None] * intrinsics[:2] + intrinsics[2:]
    if not np.isfinite(uv).all() or np.any(uv < -.5) or np.any(uv > 8192):
        raise ValueError('invalid stereo projection')
    u,v = np.rint(uv/6).astype(int).T
    mask = np.zeros((v.max()+1,u.max()+1),bool)
    mask[v,u] = True
    groups,_ = label(mask,structure=np.ones((3,3),bool))
    return np.bincount(groups.ravel())[groups[v,u]] >= 9


def tiny_spot(points, center, quat, intrinsics, gray):
    """B0 stride-six stereo only. Reject lines and incomplete image patches."""
    if np.linalg.norm(np.ptp(points,axis=0)) > .012:
        return False
    optical = (points-center) @ Rotation.from_quat(quat).as_matrix()
    uv = np.rint(optical[:,:2]/optical[:,2:]*intrinsics[:2]+intrinsics[2:])
    if not np.all(np.ptp(uv,axis=0)==6) or len(np.unique(uv,axis=0))!=3:
        return False
    u,v = np.rint(uv.mean(axis=0)).astype(int)
    patch = gray[v-11:v+12,u-11:u+12]
    if patch.shape!=(23,23):
        return False
    bright = patch > np.median(patch)+50
    groups,_ = label(bright,structure=np.ones((3,3),bool))
    if not groups[11,11]:
        return False
    bright = groups==groups[11,11]
    if bright[[0,-1]].any() or bright[:,[0,-1]].any():
        return False
    if not 12<=bright.sum()<=144:
        return False
    pixels = np.argwhere(bright)
    axes = np.ptp(pixels,axis=0)+1
    return (axes.max()<=1.5*axes.min() and bright.sum()>=.55*axes.prod()
            and np.linalg.norm(pixels.mean(axis=0)-11)<=5)


def connected_free(mask):
    """Retain only cells sharing a face with another candidate free cell."""
    keep = np.zeros_like(mask)
    for axis in range(3):
        view = np.moveaxis(mask, axis, 0)
        dest = np.moveaxis(keep, axis, 0)
        pair = view[1:] & view[:-1]
        dest[1:] |= pair
        dest[:-1] |= pair
    return keep


class ProbabilityMap:
    """Fixed inspection volume, x/y/z in metres in the sweep observer frame."""
    def __init__(self, origin=(-4., -9., -8.), shape=(210, 160, 110), *, check_isolation=False):
        self.check_isolation=check_isolation
        self.origin = np.asarray(origin, float)
        self.shape = tuple(shape)
        self.stride = np.array([shape[1]*shape[2], shape[2], 1])
        n = int(np.prod(shape))
        self.odds = np.zeros(n, np.int8)  # one step = 0.45 log odds
        # Retain observations rejected for surface mapping separately.
        self.weak_rays = np.zeros(n, np.uint16)
        self.weak_hits = np.zeros(n, np.uint16)
        # Diagnostic short-step veto, separate from cumulative hit history.
        self.pending_weak = np.zeros(n, bool)
        self.weak_streak = np.zeros(n, np.uint8)
        self.weak_near = np.zeros(n, np.uint16)
        self.near = np.zeros(n, np.uint8)
        self.sources = np.zeros(n, np.uint8)
        self.sonar = np.zeros(n, bool)
        self.hit_count = np.zeros(n, np.uint16)
        self.dense = np.zeros(n, np.uint16)
        self.blocked = np.zeros(n, bool)
        self.first = np.zeros(n, np.int32)
        self.repeated = np.zeros(n, bool)
        self.weak_first = np.zeros(n, np.int32)
        self.weak_repeat = np.zeros(n, bool)
        self.passage = np.zeros(n, np.uint8)
        self.candidate_free = np.zeros(n, bool)
        self.observers = [None]
        self.last = (-1, -1)
        self.epoch = None
        self.stats = Counter()

    def keys(self, xyz):
        # Demo guard: points outside the fixed B0 volume clamp to the border
        # instead of aborting the whole run (a manual pilot can drive out).
        idx = np.floor((xyz-self.origin)/STEP_M).astype(np.int32)
        np.clip(idx, 0, np.asarray(self.shape)-1, out=idx)
        return idx @ self.stride

    def _views(self, keys, center, stamp, *, weak=False):
        """Check time and translation against an earlier independent view."""
        first_seen = self.weak_first if weak else self.first
        repeated = self.weak_repeat if weak else self.repeated
        if not len(keys):
            return
        keys = keys[~repeated[keys]]
        first = first_seen[keys]
        first_seen[keys[first == 0]] = len(self.observers)-1
        for j in np.unique(first[first > 0]):
            t, old = self.observers[j]
            if stamp-t >= MIN_VIEW_TIME_NS and np.linalg.norm(center-old) >= MIN_VIEW_SHIFT_M:
                repeated[keys[first == j]] = True


    def record_center(self, stamp, epoch, position):
        """Tag sampled centres only, no interpolation over gaps or pose jumps."""
        if (stamp,0)!=self.last or epoch!=self.epoch:
            raise ValueError('unmatched body observation')
        xyz = np.asarray(position,float)
        if xyz.shape!=(3,) or not np.isfinite(xyz).all():
            raise ValueError('invalid body position')
        key = self.keys(xyz)
        index = np.floor((xyz-self.origin)/STEP_M).astype(int)
        # Six voxels is a search neighbourhood only. It does not certify clearance.
        lo = np.maximum(index-6,0)
        hi = np.minimum(index+7,self.shape)
        cells = np.indices(hi-lo).reshape(3,-1).T+lo
        close = np.sum((self.origin+(cells+.5)*STEP_M-xyz)**2,axis=1)<=.60**2
        keys = cells[close] @ self.stride
        self.passage[keys] = np.maximum(self.passage[keys],1)
        self.passage[key] = 2

    def trace(self, center, ends, blind, near_limit):
        """3-D grid traversal. Stop each ray before the first conflicting cell."""
        if not len(ends):
            return np.empty(0, int), np.empty(0, int)
        self.keys(ends)  # endpoints and origin must be inside the bounded grid
        delta = ends-center
        length = np.linalg.norm(delta, axis=1)
        good = length > blind
        direction = delta[good]/length[good,None]
        length = length[good]-blind
        start = (center+blind*direction-self.origin)/STEP_M
        cell = np.floor(start).astype(np.int32)
        step = np.sign(direction).astype(np.int32)
        dt = np.full_like(direction, np.inf)
        np.divide(STEP_M, abs(direction), out=dt, where=direction!=0)
        edge = np.where(step>0,cell+1-start,start-cell)
        crossing = np.full_like(direction,np.inf)
        np.multiply(edge,dt,out=crossing,where=step!=0)
        enter = np.zeros(len(cell))
        traversed, near = [], []
        while len(cell):
            inside = ((cell>=0)&(cell<self.shape)).all(axis=1)
            if not inside.all():
                raise ValueError('ray escaped map bounds')
            key = cell @ self.stride
            stop = self.blocked[key]
            leave = np.min(crossing,axis=1)
            # A ray touching a corner for zero length is not free evidence.
            valid = np.minimum(leave,length)-enter > 1e-8
            # A later return beyond an old blocker contradicts it, but cannot
            # clear the shadow until subsequent frames see it become tentative.
            traversed.append(key[valid])
            near.append(key[valid & (enter+blind < near_limit)])
            more = (~stop) & (leave < length-1e-9)
            if not more.any():
                break
            enter = leave[more]
            crossing, step, dt = crossing[more], step[more], dt[more]
            axes = crossing<=enter[:,None]+1e-10
            cell = cell[more]+step*axes
            crossing[axes]+=dt[axes]
            length = length[more]
        def merged(parts):
            return np.unique(np.concatenate(parts)) if parts else np.empty(0,int)
        return merged(traversed), merged(near)

    def observe(self, stamp, epoch, center, hits, ends, *, sonar, tentative=None, weak_ends=None,
                isolated=None, blind=.30, extra_rays=()):
        """FLS first on a timestamp tie. Evidence is deduplicated within each scan."""
        order = (int(stamp), int(not sonar))
        if not epoch or self.epoch not in (None,epoch) or stamp<=0 or order<=self.last:
            raise ValueError('mixed epoch or late/repeated sample')
        center = np.asarray(center,float)
        if center.shape!=(3,) or not np.isfinite(center).all():
            raise ValueError('invalid sensor origin')
        for a in (hits, ends):
            if a.ndim!=2 or a.shape[1]!=3 or not np.isfinite(a).all():
                raise ValueError('invalid sensor points')
        self.keys(center)
        keys,count = np.unique(self.keys(hits),return_counts=True)
        self.keys(ends)
        self.epoch,self.last = epoch,order
        self.observers.append((stamp,center.copy()))
        if sonar:
            self.sonar[keys] = True
        else:
            self._views(keys,center,stamp)
            self.dense[keys[count>=3]] += 1
        self.weak_repeat[keys] = False
        self.weak_first[keys] = 0
        self.hit_count[keys] += 1
        self.blocked[keys] = True
        # Discarding a depth endpoint must not discard its visibility history.
        # Weak votes cannot clear blockers or enter the strong log odds.
        if tentative is not None:
            tentative_keys = np.unique(self.keys(tentative))
            transient = tentative_keys
            self.weak_hits[transient] += 1
            transient = transient[~self.blocked[transient]]
            self.blocked[transient] = True
        if weak_ends is not None and len(weak_ends):
            weak, close = self.trace(center,weak_ends,.30,1.5)
            clear = weak[~self.blocked[weak]]
            self.weak_rays[clear] += 1
            self._views(clear,center,stamp,weak=True)
            self.weak_near[close[~self.blocked[close]]] += 1
        miss, near = self.trace(center,ends,blind,1.5)
        # Synchronous fans share blockers and contribute at most one vote per cell.
        for origin, rays, minimum in extra_rays:
            other, close = self.trace(origin, rays, minimum, 1.5)
            miss = np.union1d(miss, other)
            near = np.union1d(near, close)
        if tentative is not None:
            self.blocked[transient] = False
            miss = np.setdiff1d(miss, transient, assume_unique=True)
            near = np.setdiff1d(near, transient, assume_unique=True)
        miss = np.setdiff1d(miss, keys, assume_unique=True)
        near = np.setdiff1d(near, keys, assume_unique=True)
        self.pending_weak[miss] = False
        self.weak_streak[miss] = 0
        if tentative is not None:
            # Endpoints win ties, even when another ray crossed this cell.
            self.pending_weak[tentative_keys] = True
            # Saturate until a later trusted crossing. Any non-isolated
            # endpoint in the cell wins, even when an isolated one is present.
            streak=self.weak_streak
            streak[tentative_keys]=np.minimum(3,streak[tentative_keys]+1)
            if isolated is None:
                streak[tentative_keys]=3
            else:
                streak[self.keys(tentative[~isolated])]=3
        self.sources[miss] |= 1 if sonar else 2
        self.near[near] = np.minimum(250, self.near[near]+1)
        self.odds[miss] = np.maximum(-8,self.odds[miss]-1)
        self.blocked[miss[self.odds[miss]<=0]] = False
        # The latest hit invalidates prior clearance, including old view support.
        self.odds[keys] = np.clip(self.odds[keys]+2, 2, 8)
        self.near[keys] = 0
        self.sources[keys] = 0
        self.blocked[keys] = self.sonar[keys] | self.repeated[keys]
        name = 'fls' if sonar else 'stereo'
        self.stats[name+'_frames'] += 1
        self.stats[name+'_rays'] += len(ends) + sum(len(rays) for _, rays, _ in extra_rays)
        self.stats[name+'_miss_votes'] += len(miss)

    def soft_conflicts(self):
        """B0 experiment only. Never change the shared map or clear a new cell."""
        # Reserve two log-odds increments per isolated frame. Still require
        # at least four net free increments after the penalty.
        return (self.pending_weak & (self.weak_streak>0) & (self.weak_streak<=2)
                & (self.odds.astype(int)+2*self.weak_streak<=-4)
                & (self.sources==3) & (self.near>=4)
                & (self.hit_count==0) & ~self.sonar)

    def stereo(self, stamp, epoch, center, xyz, quat, fb, *, intrinsics=None, gray=None):
        z = (xyz-center) @ Rotation.from_quat(quat).as_matrix()[:,2]
        valid = (z>=.7)&(z<=DEPTH_LIMIT_M)
        hits = xyz[valid]
        z = z[valid]
        connected = None
        if self.check_isolation and intrinsics is not None and len(hits)>=9:
            connected = connected_samples(hits,center,quat,z,intrinsics)
        keep = stereo_support(hits,z,check_isolation=self.check_isolation,connected=connected)
        # Use acoustic support only to retain optical surface detail.
        # LR-valid sparse points contribute navigation prefixes, never surface misses.
        tentative = hits[~keep]
        weak_dirs = (tentative-center)/z[~keep,None]
        cutoff = reserve_voxel_end(navigation_depth(z[~keep],fb),weak_dirs)
        weak_ends = center+weak_dirs*cutoff[:,None]
        keys = self.keys(tentative)
        candidate = self.sonar[keys].copy()
        for offset, width in zip(self.stride, self.shape):
            for sign in (-1,1):
                neighbor = keys + sign*offset
                axis = (keys//offset) % width + sign
                good = (axis>=0) & (axis<width)
                candidate[good] |= self.sonar[neighbor[good]]
        supported = tentative[candidate]
        tentative = tentative[~candidate]
        isolated=None
        spots=[]
        if self.check_isolation and len(tentative):
            counts=cKDTree(hits).query_ball_point(tentative,.09,return_length=True)
            isolated=counts<=2
            if gray is not None and intrinsics is not None:
                cells=keys[~candidate]
                eligible=((counts==3) & (self.sources[cells]==3) & (self.near[cells]>=4)
                          & (self.odds[cells]==-8) & (self.hit_count[cells]==0)
                          & (self.weak_streak[cells]==0))
                for cell in np.unique(cells[eligible]):
                    idx=np.flatnonzero(cells==cell)
                    if (len(idx)==3 and eligible[idx].all()
                            and tiny_spot(tentative[idx],center,quat,intrinsics,gray)):
                        isolated[idx]=True
                        spots.append(cell)
        self.stats['stereo_rejected'] += len(tentative)
        hits,z = hits[keep],z[keep]
        directions = (hits-center)/z[:,None]
        limit = reserve_voxel_end(free_depth(z,fb),directions)
        self.observe(stamp,epoch,center,np.vstack((hits,supported)),center+directions*limit[:,None],sonar=False,tentative=tentative,weak_ends=weak_ends,isolated=isolated)
        if spots:
            # Spend both isolated-frame votes at once. Any repeat vetoes.
            self.weak_streak[spots]=2

    def snapshot(self, *, navigation=False):
        """Preserve raw hits independently of planning confidence."""
        counts = np.ones((3,3,3),np.uint8)
        def neighbors(flat):
            return convolve(flat.reshape(self.shape).astype('u1'),counts,mode='constant').ravel()
        dense = self.repeated & (self.dense>=3)
        patch = dense & (neighbors(dense)>=6)
        support = neighbors(self.sonar)
        supported = patch | (self.repeated & (support>=3))
        acoustic = self.sonar & ((self.hit_count>=2) | (support>=3))
        # Dense acoustic surfaces remain protected even in a multi-view conflict.
        occupied = ((acoustic | supported) & (self.odds>=2)) | (self.sonar & (support>=6))
        # Reserve three 10 cm cells around measured blockers for pose and beam uncertainty.
        guard = maximum_filter(occupied.reshape(self.shape), size=7, mode="constant").ravel()
        evidence = (self.near>0) | (self.sources==3)
        free = (self.odds<0) & evidence & ~guard
        state = np.full(len(self.odds),-1,np.int8)
        state[connected_free(free.reshape(self.shape)).ravel()]=0
        state[occupied]=1
        # Past passage and corroborated line of sight affect exploration costs
        # only. Never certify a full voxel or robot radius from a centre sample.
        unopposed = (self.hit_count==0) & (self.weak_hits==0)
        supported = (self.odds<0) | self.weak_repeat
        nearby = (self.passage==1) & supported
        self.candidate_free = ((state==-1) & ~guard & unopposed
                               & ((self.passage==2) | nearby))
        if navigation:
            # Independent navigation prior. One short crossing carries half
            # a trusted miss, a distant crossing one quarter. Saturate at 1.5
            # misses so repeated correlated frames cannot certify a passage.
            eligible = (state==-1) & unopposed & ~guard & (self.sources==0)
            units = self.weak_rays.astype(np.float32)+self.weak_near
            self.navigation_odds = np.where(eligible, -.1125*np.minimum(units,6), 0.)
        return state.reshape(self.shape)
