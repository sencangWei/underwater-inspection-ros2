"""Read-only fixed-depth B0 sweep. Unknown and known obstacles use different envelopes."""
from itertools import product
from types import SimpleNamespace

import numpy as np

from dwb_shadow.near_field import EQUIPMENT, SAFETY
from rolling_motion import SPEED_MPS, stopping_m, world_xy, REACTION_S, BRAKE_DECEL_MPS2
from swept_clearance import SweptClearance


def probe(grid, start, direction, drift, yaw, limit=SPEED_MPS, *, independent_margin=False, reconcile=False, retreat=False, damped=False, weight_isolated=False, restart=False, b0_footprint=False):
    """Check a short translation only. Never certify a route or change occupancy."""
    if (not np.isfinite([*start,*direction,*drift,yaw,limit]).all()
            or not 0 < limit <= SPEED_MPS or np.linalg.norm(drift)>limit+1e-6
            or np.linalg.norm(direction)<=1e-9):
        return dict(reason='invalid_motion')
    step=float(grid['resolution'])
    state=grid['state']
    origin=np.asarray(grid['origin'])
    z=origin[2]-start[2]+np.arange(state.shape[2]+1)*step
    if z[0]>=-.42 or z[-1]<=.32:
        return dict(reason='outside_grid')
    slab=(z[1:]>=-.42)&(z[:-1]<=.32)
    # B0 physics hull and foam in FLU, with extra vertical allowance.
    body=(z[1:]>=-.24)&(z[:-1]<=.20)
    geom=SimpleNamespace(voxels=state,origin=origin,step=step)
    command=world_xy(-yaw,direction)
    residual=world_xy(-yaw,drift)
    reach=.25*limit+stopping_m(limit)
    lo=-reach*((command < -1e-10)|(residual < -.001))
    hi=reach*((command > 1e-10)|(residual > .001))
    side_step=retreat and abs(command[0])<1e-10 and command[1]<0
    # Only the B0 sway controller applies damping on the uncommanded
    # axis. Keep the full obstacle envelope and commanded braking reach.
    passive=np.abs(residual)*(.25+REACTION_S)+residual**2/(2*BRAKE_DECEL_MPS2)
    def poses(lower,upper):
        return [(*np.add(start[:2],world_xy(yaw,p)),yaw) for p in product(*zip(lower,upper))]
    # Keep the entire previous obstacle margin, including behind the vehicle.
    suspect=grid['measured'][:,:,slab] & (grid['log_odds'][:,:,slab]>=np.log(.85/.15))
    # Diagnostic only. Correlated stereo hits cannot by themselves harden the
    # outer margin. All endpoints still veto the equipment sweep below.
    if independent_margin:
        suspect &= grid['raw_sonar'][:,:,slab] | grid['independent_view'][:,:,slab]
    # Pure starboard escape. A port-side optical suspect already outside
    # the padded hull need not prevent separation. Include the entire voxel
    # and require non-closing lateral drift. Confirmed and sonar cells stay.
    if side_step and (residual[1]<=0 or damped):
        port=world_xy(yaw,[0.,1.])
        x=origin[0]-start[0]+step*(np.arange(state.shape[0])+.5)
        y=origin[1]-start[1]+step*(np.arange(state.shape[1])+.5)
        edge=x[:,None]*port[0]+y[None,:]*port[1]-.5*step*np.abs(port).sum()
        extra=stopping_m(residual[1])+.25*residual[1] if residual[1]>0 else 0.
        suspect &= (edge[:,:,None]<=EQUIPMENT[1]+.035+extra) | grid['raw_sonar'][:,:,slab]
    hard=((state[:,:,slab]==1)|suspect).any(2)
    envelope=SweptClearance(geom,hard.astype('i1'),half_axes=SAFETY)
    result=envelope.check(start[:2],yaw,poses(lo,hi),convex_envelope=True,details=True)
    if not result.allowed:
        blockers=[]
        if result.cells:
            for i,j in result.cells.occupied:
                for k in np.flatnonzero(slab)[(state[i,j,slab]==1) | suspect[i,j]]:
                    idx=(i,j,k)
                    blockers.append(dict(xyz=(origin+(np.array(idx)+.5)*step).round(4).tolist(),
                                         occupied=bool(state[idx]==1),
                                         sonar=bool(grid['raw_sonar'][idx]) if 'raw_sonar' in grid else None,
                                         hits=int(grid['hit_count'][idx])))
        return dict(reason=result.reason,blockers=blockers)
    # Weak-only cells cannot establish clearance. Retain strong endpoints by default.
    weak=grid['weak_hits'][:,:,body]>0
    unresolved=grid['pending_weak'][:,:,body] | (grid['log_odds'][:,:,body]>=0)
    if weight_isolated:
        unresolved &= ~(grid['soft_conflict'][:,:,body] & (state[:,:,body]==0))
    hits=grid['hit_count'][:,:,body]>0
    # Treat only an unopposed, measured, negative log-odds ray as additional
    # traversal evidence. No centre history or weak ray alone clears a cell.
    free=(state[:,:,body]==0)|(grid['measured'][:,:,body] & (grid['log_odds'][:,:,body]<0))
    free &= ~(weak & unresolved)
    # Each strong endpoint resets near votes and raises odds to at least +2.
    # Require subsequent trusted close crossings, never age alone.
    if reconcile:
        retired=(hits & free & (grid['log_odds'][:,:,body]<0)
                 & (grid['near_votes'][:,:,body]>=2)
                 & ~grid['raw_sonar'][:,:,body] & ~grid['independent_view'][:,:,body]
                 & ~grid['pending_weak'][:,:,body] & (state[:,:,body]!=1))
        hits &= ~retired
    cells=np.where(hits.any(2),1,np.where(free.all(2),0,-1))
    # Offset the box to include the cameras at x=.30 without extending the
    # stern. The initial and translated boxes carry the same pose allowance.
    # This is a diagnostic envelope, not evidence that its interior is free.
    offset=(.30-EQUIPMENT[0])*.5
    shift=world_xy(yaw,[offset,0.])
    half=EQUIPMENT+np.array([offset,0.])+.035
    if restart:
        # Secondary test only, after the ordinary sweep passed. Keep the
        # previous pose allowance on both longitudinal edges as hysteresis.
        half[0] += .035
    check=SweptClearance(geom,cells,half_axes=half)
    if side_step and damped:
        lo[0]=-passive[0] if residual[0]<0 else 0.
        hi[0]=passive[0] if residual[0]>0 else 0.
        hi[1]=passive[1] if residual[1]>0 else 0.
    moved=[(x+shift[0],y+shift[1],a) for x,y,a in poses(lo,hi)]
    result=check.check(start[:2]+shift,yaw,moved,convex_envelope=True,details=True)
    # A damped component can consume at most 10 mm of the existing
    # 35 mm pose allowance. Never exempt a contact or an out-of-grid sweep.
    # The full commanded strip still needs evidence, including its corners.
    if (side_step and damped and result.reason=='unknown_new'
            and np.hypot(passive[0],hi[1])<=.010):
        end=start[:2]+shift+world_xy(yaw,[0.,-reach])
        result=check.check(start[:2]+shift,yaw,[(*end,yaw)],convex_envelope=True,details=True)
    if (b0_footprint and side_step and damped and result.reason=='unknown_new'
            and np.hypot(passive[0],hi[1])<=.010):
        # The full rectangular sweep above already vetoed occupied cells,
        # endpoints and grid exits. For unknown space, cover the B0 hull +
        # corner sensors and the central stereo bar separately. Keep the
        # same padding, restart extension and commanded braking distance.
        padding=.035 + (.035 if restart else 0.)
        for front,width in ((.24,EQUIPMENT[1]),(.30,.20)):
            offset=(front-EQUIPMENT[0])*.5
            center=start[:2]+world_xy(yaw,[offset,0.])
            axes=(EQUIPMENT[0]+offset+padding,width+.035)
            part=SweptClearance(geom,cells,half_axes=axes)
            end=center+world_xy(yaw,[0.,-reach])
            result=part.check(center,yaw,[(*end,yaw)],convex_envelope=True,details=True)
            if not result.allowed:
                break
    if result.cells is None:
        return dict(reason=result.reason)
    ij=np.asarray(result.cells.new_unknown,dtype=int).reshape(-1,2)
    missing=~free[ij[:,0],ij[:,1]]
    measured=grid['measured'][ij[:,0],ij[:,1]][:,body]
    weak=(grid['weak_rays'][ij[:,0],ij[:,1]][:,body]>0)|weak[ij[:,0],ij[:,1]]
    reason='endpoint' if result.reason=='occupied' else result.reason
    endpoints=[]
    if reconcile:
        for i,j in result.cells.occupied:
            for k in np.flatnonzero(body)[hits[i,j]]:
                index=(i,j,k)
                endpoints.append(dict(xyz=(origin+(np.array(index)+.5)*step).round(4).tolist(),
                                      log_odds=float(grid['log_odds'][index]),
                                      hits=int(grid['hit_count'][index]),
                                      near=int(grid['near_votes'][index]),
                                      sonar=bool(grid['raw_sonar'][index]),
                                      independent=bool(grid['independent_view'][index])))
    return dict(reason=reason,**(dict(endpoints=endpoints) if reconcile else {}),unknown=int(missing.sum()),
                no_ray=int((missing & ~measured & ~weak).sum()),
                weak_only=int((missing & ~measured & weak).sum()),
                measured_pending=int((missing & measured).sum()))
