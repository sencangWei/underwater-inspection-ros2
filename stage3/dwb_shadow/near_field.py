"""Fixed-depth B0 translation checks in sweep_shadow XY (+Y port)."""
from itertools import product
from types import SimpleNamespace

import numpy as np
from rolling_motion import SPEED_MPS, stopping_m, world_xy
from swept_clearance import SweptClearance

# Use the stage4 equipment half-axes as conservative evidence boundaries.
# Protruding cameras do not extend the unknown exemption. Keep the existing
# larger safety box for every obstacle, including those behind the motion.
EQUIPMENT = np.array([.235, .2875])
SAFETY = np.array([.46, .52])


def check_motion(grid, start, direction, drift, yaw, limit, *, coverage=None):
    """Test one speed. Movement and drift are both map-frame vectors."""
    if (not np.isfinite([*start,*direction,*drift,yaw,limit]).all()
            or not 0 < limit <= SPEED_MPS or np.linalg.norm(drift)>limit+1e-6
            or np.linalg.norm(direction)<=1e-9):
        return dict(reason='invalid_motion')
    step=float(grid['resolution'])
    origin=np.asarray(grid['origin'])
    state=grid['state']
    z=origin[2]-start[2]
    if z>=-.42 or z+step*state.shape[2]<=.32:
        return dict(reason='outside_grid')
    edges=z+np.arange(state.shape[2]+1)*step
    slab=(edges[1:]>=-.42)&(edges[:-1]<=.32)
    suspect=grid['measured'][:,:,slab] & (grid['log_odds'][:,:,slab]>=np.log(.85/.15))
    band=state[:,:,slab]
    hard=((band==1)|suspect).any(2)
    cells=np.where(hard,1,np.where((band==0).all(2),0,-1))
    # The geometric checker uses the given XY lattice, without a frame transform.
    volume=SimpleNamespace(voxels=state,origin=origin,step=step)
    checker=SweptClearance(volume,cells,half_axes=SAFETY)
    command=world_xy(-yaw,direction)
    residual=world_xy(-yaw,drift)
    negative=(command < -1e-10)|(residual < -.001)
    positive=(command > 1e-10)|(residual > .001)
    reach=.25*limit+stopping_m(limit)
    # Include both translation extremes on each axis when drift opposes motion.
    poses=[(*np.add(start[:2],world_xy(yaw,offset)),yaw)
           for offset in product(*zip(-reach*negative,reach*positive))]
    result=checker.check(start[:2],yaw,poses,convex_envelope=True,details=True)
    if result.cells is None:
        return dict(reason=result.reason)
    if coverage is not None:
        # Count only unknown cells newly swept, not cells underneath the starting hull.
        # Expose the evidence without modifying the clearance decision.
        ij=np.asarray(result.cells.new_unknown,dtype=int).reshape(-1,2)
        keys=(ij[:,0],ij[:,1])
        unknown=band[keys]==-1
        observed=grid['measured'][keys][:,slab]
        weak=(grid['weak_rays'][keys][:,slab]>0)|(grid['weak_hits'][keys][:,slab]>0)
        coverage.update(unknown=int(unknown.sum()),
                        no_ray=int((unknown & ~observed & ~weak).sum()),
                        weak_only=int((unknown & ~observed & weak).sum()),
                        measured_pending=int((unknown & observed).sum()))
    # A column inside the starting safety margin may still be ahead of
    # the equipment. Require its full height to be clear on approaching sides.
    indices=np.asarray(result.cells.initial_only_unknown).reshape(-1,2)
    centers=origin[:2]+(indices+.5)*step-start[:2]
    c,s=np.cos(yaw),np.sin(yaw)
    local=centers@np.array([[c,-s],[s,c]])
    radius=.5*step*(abs(c)+abs(s))
    ahead=((local+radius>EQUIPMENT)&positive)|((-local+radius>EQUIPMENT)&negative)
    margin=int(ahead.any(axis=1).sum())
    reason='unknown_margin' if result.allowed and margin else result.reason
    return dict(reason=reason,occupied=result.occupied_cells,new_unknown=result.new_unknown_cells,
                margin_unknown=margin,other_initial_unknown=len(indices)-margin,reach_m=reach)


def translation_limit(grid,start,direction,drift,yaw,diagnostics=None):
    for limit in (SPEED_MPS,.04,.03,.02,.01):
        result=check_motion(grid,start,direction,drift,yaw,limit)
        if diagnostics is not None:
            diagnostics.update(result,checked_speed=limit)
        if result['reason']=='clear':
            return limit
        if result['reason']=='invalid_motion':
            break
    return 0.
