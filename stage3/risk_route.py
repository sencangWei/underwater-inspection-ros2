"""Experimental route queries in sweep_shadow. Never publishes control commands."""
from heapq import heappop, heappush
from itertools import product
from math import dist, sqrt
import numpy as np
from scipy.ndimage import distance_transform_edt, uniform_filter

STEPS = [(d, dist(d,(0,0,0))) for d in product((-1,0,1), repeat=3) if any(d)]


def search(cost, start, goal):
    """26-connected A*. Infinite cells include a segment sampling allowance."""
    if not np.isfinite(cost[start]) or not np.isfinite(cost[goal]):
        return []
    queue = [(dist(start,goal), 0., start)]
    best, parent = {start:0.}, {}
    nx,ny,nz = cost.shape
    while queue:
        _, g, cell = heappop(queue)
        if g != best[cell]:
            continue
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parent[cell]
                path.append(cell)
            return path[::-1]
        x,y,z = cell
        for (i,j,k), length in STEPS:
            nxt = (x+i,y+j,z+k)
            if not (0<=nxt[0]<nx and 0<=nxt[1]<ny and 0<=nxt[2]<nz):
                continue
            new = g + length*(cost[cell]+cost[nxt])*.5
            if new < best.get(nxt, float('inf')):
                parent[nxt],best[nxt] = cell,new
                heappush(queue,(new+dist(nxt,goal),new,nxt))
    return []


def edge_radius(radius, step):
    # Distance squared along an edge = linear interpolation of endpoint
    # distances squared minus t*(1-t)*edge_length**2. Use the longest edge
    # and the circumscribed sphere of each occupied voxel.
    half = sqrt(3)*step/2
    return sqrt((radius+half)**2+half**2)


def weak_optical(state, measured, odds, raw_sonar, dense_frames):
    # Isolated stereo returns stay uncertain. Never promote them to free.
    return (state==-1) & measured & (odds>=0) & ~raw_sonar & (dense_frames==0)


def fields(state, measured, odds, step, *, block_suspects=False, weak=None, weak_rays=None, weak_hits=None, candidate_free=None, navigation_odds=None):
    if not np.isfinite(odds).all() or not np.isin(state,[-1,0,1]).all():
        raise ValueError('invalid occupancy evidence')
    p = 1/(1+np.exp(-odds))
    suspect = measured & (p>=.85) & (state!=1)
    if weak is not None and not block_suspects:
        suspect &= ~weak
    hard = (state==1) | (suspect & block_suspects)
    # One trusted traversal can lower route cost immediately. No observation
    # never counts as a miss. Keep the independent execution gate unchanged.
    risk = np.select([~measured,p<.30,p<.45,p<.65],[5.,0.,.5,3.],default=9.)
    if weak_rays is not None and weak_hits is not None:
        # Low-quality optical paths only rank unverified exploration options.
        # Never change occupancy, confirmed free cells or the execution mask.
        crossing = ~measured & (weak_hits==0) & (weak_rays>0)
        if navigation_odds is None:
            risk[crossing] -= .25*np.minimum(weak_rays[crossing],4)
        else:
            # Replace the legacy weak-ray bonus. Never count the same ray twice.
            evidence=np.clip(-navigation_odds[crossing]/.675,0.,1.)
            risk[crossing] -= 3.*evidence
        risk[~measured & (weak_hits>0)] = 5.5
    if candidate_free is not None:
        # Rank this below trusted free cells, never waive the execution test.
        supported = candidate_free & (state==-1) & ~suspect
        risk[supported] = np.minimum(risk[supported], 1.5)
    def clearance(mask):
        return distance_transform_edt(np.pad(mask,1),sampling=step)[1:-1,1:-1,1:-1]
    gap = clearance(~hard)
    if weak is not None and not block_suspects:
        risk[weak] = 5.5
    inner,outer = edge_radius(.34,step),edge_radius(.49,step)
    soft = np.clip((outer-gap)/(outer-inner),0.,1.)
    cost = 1 + risk + uniform_filter(risk,size=5,mode='nearest') + 12*soft**2
    # An unconfirmed high score penalizes the whole vehicle footprint.
    # Such cells remain excluded from execution regardless of route cost.
    if suspect.any() and not block_suspects:
        cost += 15*np.clip((outer-distance_transform_edt(~suspect,sampling=step))/.49,0.,1.)
    cost[gap<=inner] = np.inf
    execution = clearance((state==0)&~hard) > outer
    return cost, execution, gap, hard


def plan(grid, start, goal, *, block_suspects=False):
    """Local box with a two-metre border. Queries snap to voxel centres."""
    if str(grid['frame']) not in ('sweep_shadow','stage3_odom'):
        raise ValueError('wrong frame')
    step, origin = float(grid['resolution']), grid['origin']
    state = grid['state']
    ijk = np.floor((np.array([start,goal])-origin)/step).astype(int)
    if np.any(ijk<0) or np.any(ijk>=state.shape):
        raise ValueError('outside map')
    border = int(np.ceil(2/step))
    lo = np.maximum(ijk.min(0)-border,0)
    hi = np.minimum(ijk.max(0)+border+1,state.shape)
    box = tuple(map(slice,lo,hi))
    state, measured, odds = state[box],grid['measured'][box],grid['log_odds'][box]
    weak = None
    if 'dense_frames' in grid:
        weak = weak_optical(state,measured,odds,grid['raw_sonar'][box],grid['dense_frames'][box])
    traces = {k:grid[k][box] for k in ('weak_rays','weak_hits','candidate_free','navigation_odds') if k in grid}
    cost, certified, gap, hard = fields(state,measured,odds,step,
                                        block_suspects=block_suspects,weak=weak,**traces)
    a,b = [tuple(map(int,q)) for q in ijk-lo]
    strict = search(np.where(certified,cost,np.inf),a,b)
    path = strict or search(cost,a,b)
    xyz = origin+(lo+.5)*step
    def points(indices):
        return (xyz+step*np.array(indices)).round(5).tolist() if indices else []
    result = dict(path=points(path), endpoints=points([a,b]), strict_path=bool(strict),
                  strict_cells=int(certified.sum()), stamp=int(grid['stamp']),
                  blocked_endpoints=[bool(not np.isfinite(cost[q])) for q in (a,b)])
    if path:
        idx=tuple(np.array(path).T)
        if 'candidate_free' in traces:
            result['candidate_centers'] = int(traces['candidate_free'][idx].sum())
        result.update(length_m=sum(dist(i,j)*step for i,j in zip(path,path[1:])),
                      unknown=int((~measured[idx]).sum()),pending=int(((state[idx]==-1)&measured[idx]).sum()),
                      free=int((state[idx]==0).sum()),min_hard_center_distance=float(gap[idx].min()))
    return result, (state,measured,odds,cost,hard,a,b,path)
