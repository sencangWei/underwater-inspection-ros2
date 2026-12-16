"""Post-run FLS provenance and layer agreement. No pose alignment or map updates."""
import json
import re

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from audit import raw_distances


def fields(line):
    return dict(re.findall(r'(\w+)=(\S+)',line))


def verify_factors(out,raw,stamps,active,start,end):
    if '[B0_ORBIT_' in (out/'off/native.log').read_text(errors='replace'):
        raise ValueError('orbit processing in control arm')
    lines=(out/'on/native.log').read_text(errors='replace').splitlines()
    env=json.loads((out/'on/command.json').read_text())['env']
    return verify_observations(lines,env,raw,stamps,active,start,end)


def verify_observations(lines,env,raw,stamps,active,start,end):
    fits=[fields(line) for line in lines if '[B0_ORBIT_FIT]' in line]
    if len(fits)!=1 or int(fits[0]['sectors'])<28:
        raise ValueError(f'expected one validated model, got {fits}')
    fit= fits[0]
    freeze=int(fit['frame_ns'])
    used=set()
    frames=[]
    residuals=[]
    sigmas=[]
    adaptive=env.get('B0_FLS_ADAPTIVE')=='1'
    fixed_sigma=int(env.get('B0_FLS_FIXED_UM','12000'))/1e6
    for line in lines:
        if '[B0_ORBIT_FACTOR]' not in line:
            continue
        row=fields(line)
        a,b,t,now=(int(row[key]) for key in ('p0','p1','end_ns','frame_ns'))
        if not (a<=t<b<=now and b-a<=115000000 and now>freeze and
                a not in used and b not in used and abs(raw[a]-raw[b])<=.012):
            raise ValueError('reused, future, or inconsistent FLS support')
        used.update([a,b])
        measured=raw[a]+(t-a)/(b-a)*(raw[b]-raw[a])
        if not np.isclose(measured,float(row['distance']),rtol=5.01e-6,atol=1.e-10):
            raise ValueError('native range disagrees with bag')
        if start<=now<end:
            frames.append(now)
            if 'sigma_m' not in row and (adaptive or 'B0_FLS_FIXED_UM' in env):
                raise ValueError('missing FLS uncertainty')
            sigma=float(row.get('sigma_m',.012))
            if not .004<=sigma<=.024 or (not adaptive and sigma!=fixed_sigma):
                raise ValueError('unexpected FLS uncertainty')
            sigmas.append(sigma)
            residuals.append(abs(float(row['initial_sigma']))*sigma)
    if not frames:
        raise ValueError('no acoustic factors during task')
    progress=np.interp(frames,stamps,active)
    lower=(progress>=112)&(progress<172)
    return dict(adaptive=adaptive, sigma_mm_p05_p50_p95=(np.percentile(sigmas,[5,50,95])*1000).tolist(),
                learned_radius_m=float(fit['radius']),sectors=int(fit['sectors']),
                frozen_at_active_s=float(np.interp(freeze,stamps,active)),
                task_factors=len(frames),unique_factor_pings_including_tail=len(used),
                upper_factors=int(((progress>=34)&(progress<94)).sum()),
                lower_factors=int(lower.sum()),
                lower_max_gap_s=float(np.diff(np.r_[112,progress[lower],172]).max()),
                initial_abs_residual_p95_cm=float(np.percentile(residuals,95)*100),
                factor_elapsed_s=((np.asarray(frames)-start)*1e-9).tolist())


def layer_agreement(arm, raw, events, start, finish, clock):
    # Use each arm's unmodified native poses in its own frame. Interpolate
    # only for retrospective scoring at actual ping timestamps.
    states=list(map(json.loads,(arm/'native-state.jsonl').read_text().splitlines()))
    ts=np.array([s['source_ns'] for s in states])
    times=np.array([t for t,d in raw.items() if d is not None and start<=t<finish['source_ns']])
    i=np.searchsorted(ts,times)
    keep=(i>0)&(i<len(ts))
    times,i=times[keep],i[keep]
    times=times[ts[i]-ts[i-1]<=220000000]
    active,paused=clock(times,start,events,finish)
    pos=np.array([s['position'] for s in states])
    origin=np.column_stack([np.interp(times,ts,x) for x in pos.T])
    rot=Slerp(ts,Rotation.from_quat([s['quaternion'] for s in states]))(times)
    rays=np.zeros_like(origin)
    rays[:,0]=[.24+raw[t] for t in times]
    rays[:,2]=.04
    xy=(origin+rot.apply(rays))[:,:2]
    result={}
    centers=[]
    labels=np.select([(active>=34)&(active<94)&~paused,(active>=112)&(active<172)&~paused],
                     [1,2],default=0)
    np.savetxt(arm/'observed-profiles.csv',np.column_stack((times,active,labels,xy))[labels>0],
               fmt=['%d','%.6f','%d','%.9f','%.9f'],delimiter=',',comments='',
               header='source_ns,active_s,layer,x_m,y_m')
    for layer,lo in [('upper',34),('lower',112)]:
        p=xy[(active>=lo)&(active<lo+60)&~paused]
        if len(p)<50:
            raise ValueError('insufficient layer coverage')
        v,_,rank,_=np.linalg.lstsq(np.c_[2*p,np.ones(len(p))],np.sum(p*p,axis=1),rcond=None)
        if rank!=3:
            raise ValueError('degenerate layer fit')
        radius=np.sqrt(v[2]+v[:2]@v[:2])
        centers.append(v[:2])
        err=abs(np.linalg.norm(p-v[:2],axis=1)-radius)
        result[layer]=dict(n=len(p),radius_m=float(radius),center_xy_m=v[:2].tolist(),
                           profile_p95_cm=float(np.percentile(err,95)*100))
    result['center_gap_cm']=float(np.linalg.norm(centers[0]-centers[1])*100)
    return result


def acoustic_audit(run,out,events,start,finish,clock,stamps,active):
    bag=run.parent/('paired'+run.name.split('_')[-1])
    if not (bag/'metadata.yaml').exists():
        raise ValueError('missing sealed sensor capture')
    raw=raw_distances(bag)
    verified=verify_factors(out,raw,stamps,active,start,finish['source_ns'])
    layers={arm:layer_agreement(out/arm,raw,events,start,finish,clock) for arm in ('on','off')}
    return dict(verification=verified,layers=layers)
