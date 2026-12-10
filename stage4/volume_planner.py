"""Plan in a measured or synthetic three-state NED volume, with unknown blocked."""

import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from pipe_underpass import grid_astar


UNKNOWN, FREE, OCCUPIED = -1, 0, 1


class Volume:
    """Voxel indices are (north, east, depth); origin is the outer corner."""

    def __init__(self, voxels, origin, step, frame):
        voxels = np.asarray(voxels)
        self.origin = np.asarray(origin, dtype=float)
        if (frame != 'local_ned' or voxels.ndim != 3 or not all(voxels.shape)
                or self.origin.shape != (3,) or not np.isfinite(self.origin).all()
                or not math.isfinite(step) or step <= 0
                or not np.isin(voxels, [UNKNOWN, FREE, OCCUPIED]).all()):
            raise ValueError('expected a finite three-state local_ned voxel volume')
        self.voxels = np.array(voxels, dtype=np.int8, copy=True)
        self.step = float(step)

    @classmethod
    def read(cls, path):
        with np.load(path, allow_pickle=False) as d:
            return cls(d['voxels'], d['origin_ned_m'], float(d['resolution_m']), str(d['frame']))

    def write(self, path, source):
        np.savez_compressed(path, voxels=self.voxels, origin_ned_m=self.origin,
                            resolution_m=self.step, frame='local_ned', source=source)

    def index(self, point):
        return tuple(np.floor((np.asarray(point)-self.origin)/self.step).astype(int))

    def center(self, index):
        return tuple(self.origin+self.step*(np.asarray(index)+.5))


class CertifiedSpace:
    def __init__(self, volume, clearance):
        if not math.isfinite(clearance) or clearance <= 0:
            raise ValueError('expected a positive vehicle radius plus margin')
        self.volume = volume
        free = volume.voxels == FREE
        # EDT is center-to-center. Two half diagonals bound the distances
        # from the traversed and blocked cell centers to arbitrary points.
        distances = distance_transform_edt(np.pad(free, 1), sampling=volume.step)
        self.safe = free & (distances[1:-1,1:-1,1:-1] > clearance + math.sqrt(3.)*volume.step)

    def contains(self, point):
        i = self.volume.index(point)
        return all(0 <= k < n for k,n in zip(i,self.safe.shape)) and bool(self.safe[i])

    def edge_free(self, a, b):
        if not self.contains(a) or not self.contains(b):
            return False
        va = (np.asarray(a)-self.volume.origin)/self.volume.step
        vb = (np.asarray(b)-self.volume.origin)/self.volume.step
        delta = vb-va
        cuts = {0.,1.}
        for x,y,d in zip(va,vb,delta):
            if abs(d)>1e-12:
                cuts.update((k-x)/d for k in range(math.floor(min(x,y))+1, math.ceil(max(x,y))))
        cuts = sorted(t for t in cuts if 0. <= t <= 1.)
        # Each open interval lies in one certified voxel. The distance
        # certificate covers the full voxel, including its boundary faces.
        return all(self.contains(self.volume.origin+self.volume.step*(va+.5*(t+u)*delta))
                   for t,u in zip(cuts,cuts[1:]) if u>t+1e-12)

    def plan(self, start, goal, *, fixed_depth=False):
        if (any(len(p)!=3 or not all(map(math.isfinite,p)) for p in (start,goal))
                or fixed_depth and not math.isclose(start[2],goal[2],abs_tol=1e-9)):
            raise ValueError('expected finite NED endpoints at the requested depth')
        if not self.contains(start) or not self.contains(goal):
            return []
        if fixed_depth:
            # Keep 2D search at the original depth, not a nearby voxel center.
            first, last = (tuple((*self.volume.center(self.volume.index(p))[:2],start[2]))
                           for p in (start,goal))
        else:
            first,last = [self.volume.center(self.volume.index(p)) for p in (start,goal)]
        route = grid_astar(first,last,self.volume.step,self.edge_free,fixed_depth=fixed_depth)
        if not route:
            return []
        endpoints = [tuple(start),*route,tuple(goal)]
        result = [endpoints[0]]
        for point in endpoints[1:]:
            if math.dist(result[-1],point) > 1e-9:
                result.append(point)
        if not all(self.edge_free(a,b) for a,b in zip(result,result[1:])):
            return []
        return result


class FixedDepthSpace:
    """Conservative 2D clearance over an already projected three-state slab."""

    def __init__(self, volume, cells, clearance):
        if (cells.shape != volume.voxels.shape[:2] or not math.isfinite(clearance)
                or clearance<=0 or not np.isin(cells,(UNKNOWN,FREE,OCCUPIED)).all()):
            raise ValueError('invalid fixed-depth clearance projection')
        self.volume = volume
        free = cells == FREE
        distances = distance_transform_edt(np.pad(free,1),sampling=volume.step)
        self.safe = free & (distances[1:-1,1:-1]>clearance+math.sqrt(2.)*volume.step)

    def contains(self, point):
        ix, iy, _ = self.volume.index(point)
        return bool(0<=ix<self.safe.shape[0] and 0<=iy<self.safe.shape[1] and self.safe[ix,iy])

    edge_free = CertifiedSpace.edge_free
