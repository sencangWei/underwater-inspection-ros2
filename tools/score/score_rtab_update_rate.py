"""Separate admitted images, engine updates, and genuinely changed grid cells."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'stage3', _ROOT / 'stage4', _ROOT / 'src',
           _ROOT / 'experiments' / 'audits', _ROOT / 'experiments' / 'probes',
           _ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))

import argparse
from collections import Counter
from contextlib import closing
import json
from math import hypot, radians
from pathlib import Path
import sqlite3

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.serialization import deserialize_message
from rtabmap_msgs.msg import Info
from std_msgs.msg import String

from audit_b0_live_rtabmap import (GRID, INFO, POSE, RAW_LEFT, RAW_RIGHT, STATUS,
                                   clock_window, rows, source_ns, stamp_log, stat_ms, task_window)
from local_mapping_odom import admitted_stamp


def bag_at(run):
    folder = run/'derived' if (run/'derived').is_dir() else run/'raw'
    (path,) = folder.glob('*.db3')
    return closing(sqlite3.connect(f'{path.as_uri()}?mode=ro',uri=True))


def field(msg,name):
    i = msg.stats_keys.index(name) if name in msg.stats_keys else None
    return float(msg.stats_values[i]) if i is not None else None


def observed_cell_states(msg, lattice=None):
    """Return states in the fixed map lattice, ignoring padded unknown cells."""
    w,h=msg.info.width,msg.info.height
    r=float(msg.info.resolution)
    t,q=msg.info.origin.position,msg.info.origin.orientation
    if msg.header.frame_id!='stage3_map' or r<=0 or abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or abs(abs(q.w)-1)>1e-6:
        raise ValueError('expected axis-aligned stage3_map occupancy grid')
    if lattice is None:
        lattice=(r,float(t.x),float(t.y))
    scale,x0,y0=lattice
    origin=np.array([(t.x-x0)/scale,(t.y-y0)/scale])
    ij=np.rint(origin).astype(int)
    if abs(r-scale)>1e-6 or np.max(np.abs(origin-ij))>.002:
        raise ValueError('different occupancy lattice')
    v=np.asarray(msg.data,dtype=np.int8).reshape(h,w)
    yy,xx=np.nonzero(v>=0)
    return {(int(x+ij[0]),int(y+ij[1])):int(v[y,x]) for x,y in zip(xx,yy)},lattice


def changes(old,new):
    common=old.keys() & new.keys()
    return dict(known_states_changed=sum(old[k]!=new[k] for k in common),
                new_known=len(new.keys()-old.keys()), lost_known=len(old.keys()-new.keys()))


def original_measurements(source,lo,hi):
    with bag_at(source) as c:
        left,_=stamp_log(c,RAW_LEFT,lo,hi)
        right,_=stamp_log(c,RAW_RIGHT,lo,hi)
        approved=set()
        for _,b in rows(c,STATUS):
            stamp=admitted_stamp(json.loads(deserialize_message(b,String).data))
            if stamp is not None and lo<=stamp<=hi:
                approved.add(stamp)
        poses={}
        for _,b in rows(c,'/stage2/feedback/odometry'):
            m=deserialize_message(b,Odometry)
            t=source_ns(m.header.stamp)
            if t in approved:
                v,w=m.twist.twist.linear,m.twist.twist.angular
                poses[t]=(hypot(v.x,v.y),abs(w.z))
        return set(left)&set(right),poses


def moving_intervals(poses,lo,hi):
    # This is a reporting mask, not an RTAB-Map acceptance threshold.
    ticks=sorted(poses)
    segment_s={'moving':0.,'slow_or_still':0.,'unknown_pose':0.}
    moving={}
    if not ticks:
        raise ValueError('missing admitted original movement samples')
    segment_s['unknown_pose']+=(ticks[0]-lo+hi-ticks[-1])/1e9
    for t,(v,w) in poses.items():
        moving[t]='moving' if v>=.04 or w>=radians(2.) else 'slow_or_still'
    for a,b in zip(ticks,ticks[1:]):
        segment_s[moving[a] if b-a<=250_000_000 else 'unknown_pose']+=(b-a)/1e9
    return moving,segment_s


def score(source,run):
    lo,hi,_,_=task_window(source)
    raw,poses=original_measurements(source,lo,hi)
    moving,seconds=moving_intervals(poses,lo,hi)
    records={}
    grid_updates=[]
    grid_states=[]
    before={}
    grid_lattice=None
    with bag_at(run) as c:
        wall,clk=clock_window(c,lo,hi)
        l,_=stamp_log(c,'/stage3/stereo/left/camera_info',lo,hi)
        r,_=stamp_log(c,'/stage3/stereo/right/camera_info',lo,hi)
        odom,_=stamp_log(c,POSE,lo,hi)
        for _,b in rows(c,INFO):
            m=deserialize_message(b,Info)
            t=source_ns(m.header.stamp)
            if lo<=t<=hi:
                records.setdefault(t,dict(relative_s=(t-lo)/1e9,tick_ns=t,ref_id=m.ref_id,
                    loop_closure=m.loop_closure_id,small_motion=field(m,'Memory/Small_movement/'),
                    rehearsal_merge=field(m,'Memory/Rehearsal_merged/'),
                    signatures_removed=field(m,'Memory/Signatures_removed/'),
                    local_graph_size=field(m,'Memory/Local_graph_size/'),
                    processing_ms=field(m,'RtabmapROS/TimeRtabmap/ms')))
        for rec_wall,b in rows(c,GRID):
            m=deserialize_message(b,OccupancyGrid)
            t=source_ns(m.header.stamp)
            if not lo<=t<=hi:
                continue
            grid,grid_lattice=observed_cell_states(m,grid_lattice)
            same=grid==before
            delta=changes(before,grid)
            grid_updates.append(dict(tick_ns=t,relative_s=(t-lo)/1e9,changed=not same,
                observed_cells=len(grid),occupied_cells=sum(v>0 for v in grid.values()),**delta))
            if not same:
                grid_states.append(t)
            before=grid
    pairs=set(l)&set(r)
    changed=set(grid_states)
    grids={x['tick_ns'] for x in grid_updates}
    labels=Counter(moving.get(t,'unknown_pose') for t in changed)
    categories=Counter()
    for t,x in records.items():
        x['changed_grid']=t in changed
        x['published_grid']=t in grids
        x['motion_reporting_class']=moving.get(t,'unknown_pose')
        if t not in changed:
            label=('small_motion' if x['small_motion']==1 else
                   'rehearsal' if x['rehearsal_merge'] not in (None,0) else
                   'other_or_same_content')
            categories[label]+=1
    return dict(source_run=source.name, scored_run=run.name, source_window_s=(hi-lo)/1e9,
        wall_window_s=wall,clock=clk,lo_ns=lo,hi_ns=hi,
        raw_stereo_pairs=len(raw),relayed_exact_pairs=len(pairs),missing_source_pairs=len(raw-pairs),
        extra_source_pairs=len(pairs-raw),
        exact_pose_relays=len(odom),map_frames_without_admitted_pose=sorted((set(records)|grids)-(set(poses)&set(odom))),
        map_frames_without_exact_stereo=sorted((set(records)|grids)-(raw&pairs)),
        engine_callbacks=len(records), small_motion_callbacks=sum(x['small_motion']==1 for x in records.values()),
        processed_without_new_grid=dict(categories), loop_closure_callbacks=sum(x['loop_closure']>0 for x in records.values()),
        grid_messages=len(grid_updates), changed_grid_count=len(changed), changed_grid_hz=len(changed)/((hi-lo)/1e9),
        motion_reporting=dict(threshold_xy_m_s=.04,threshold_yaw_deg_s=2.,classified_source_seconds=seconds,
              changed_by_class=dict(labels), rate_by_class={k:labels[k]/s if s else None for k,s in seconds.items()}),
        processing_ms=stat_ms([x['processing_ms'] for x in records.values() if x['processing_ms'] is not None]),
        grid_transition_known_state_flips=sum(g['known_states_changed'] for g in grid_updates),
        grid_updates=grid_updates,frames=list(records.values()))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('run',type=Path)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    data=score(args.source.resolve(),args.run.resolve())
    with args.output.open('x') as f:
        json.dump(data,f,indent=2,allow_nan=False)
        f.write('\n')
    print(json.dumps({k:v for k,v in data.items() if k not in ('frames','grid_updates')},indent=2))


if __name__=='__main__':
    main()
