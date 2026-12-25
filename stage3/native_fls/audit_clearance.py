"""Paired prefix-only comparison on a closed native map archive. No commands."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
from collections import Counter
from pathlib import Path
import json
import sqlite3
import sys
from xml.etree import ElementTree
import numpy as np

from native_fls.navigation import ProbabilityMap, events, integrate, local_grid, ODOM, read_stereo_rig
from dwb_shadow.incremental import probe
from risk_route import plan
from dwb_shadow.near_field import check_motion
from pillar_corner_ranges import TOPICS, nearest
from native_fls.motion_guard import guard, CORNER_NS
from rolling_motion import SPEED_MPS
from score_live_fls import messages, Odometry, Imu, Rotation
from sensor_msgs.msg import LaserScan


def feedback(m):
    v=m.twist.twist.linear
    q=m.pose.pose.orientation
    angles=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')
    return [v.x,-v.y,v.z,*angles]


def inputs(run):
    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        streams={k:[(s,nearest(m,k)) for s,m in messages(db,topic,LaserScan)] for k,topic in TOPICS.items()}
        streams['gyro']=[(s,[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z])
                         for s,m in messages(db,'/bluerov2/imu',Imu)]
        streams['vel']=[(s,feedback(m))
                        for s,m in messages(db,'/stage2/feedback/odometry',Odometry)]
    finally:
        db.close()
    return {k:sorted(v,key=lambda pair:pair[0]) for k,v in streams.items()}


def lateral_options(query, row, preview):
    """Report short-step candidates only, never certify the rest of a path."""
    if row['guard']!='eligible' or preview['blocked_endpoints']!=[False,True]:
        return []
    return [side for side,route in query['sides'].items()
            if route['path'] and row[side]['reconciled']['reason']=='clear']


def audit(run,folder,out):
    streams=inputs(run)
    start,end=[e['source_ns'] for e in map(json.loads,(run/'pilot.jsonl').read_text().splitlines())
               if e['event'] in ('task_started','task_finished')]
    queries={r['stamp']:r for r in map(json.loads,(folder/'coverage/routes.jsonl').read_text().splitlines())
             if start<=r['stamp']<end}
    scene=run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    volume=ProbabilityMap()
    counts=Counter()
    results=[]
    for event in events(run,False,native=True):
        tick,channel,path,_=event
        integrate(volume,event,fb)
        if channel:
            continue
        with np.load(path) as packet:
            pos=packet['body_xyz']
            yaw=np.arctan2(*packet['forward'][1::-1])
        volume.record_center(tick,volume.epoch,pos)
        if tick not in queries:
            continue
        query=queries[tick]
        grid=local_grid(volume,pos,query['goal'],frame=ODOM)
        reason,drift=guard(streams,tick,yaw)
        counts[reason]+=1
        row=dict(stamp=tick,guard=reason)
        for name,item in dict(forward=query,**query['sides']).items():
            direction=(item['goal']-pos)[:2]
            previous=check_motion(grid,pos,direction,np.zeros(2),yaw,SPEED_MPS)
            if previous['reason']!=item['probe']['reason']:
                raise ValueError('baseline did not reproduce')
            candidate=probe(grid,pos,direction,np.zeros(2),yaw)
            if previous['reason']=='occupied' and candidate['reason']=='clear':
                raise ValueError('lost a prior obstacle veto')
            actual=probe(grid,pos,direction,drift,yaw) if drift is not None else None
            independent=(probe(grid,pos,direction,drift,yaw,independent_margin=True)
                         if drift is not None else None)
            reconciled=(probe(grid,pos,direction,drift,yaw,independent_margin=True,reconcile=True)
                        if drift is not None else None)
            row[name]=dict(reconciled=reconciled,baseline=item['probe'],candidate=candidate,actual=actual,
                           independent=independent)
        # Look two local goals ahead, using this prefix only.
        preview,_=plan(grid,pos,pos+2*(query['goal']-pos))
        row['preview_blocked']=preview['blocked_endpoints']
        row['lateral_options']=lateral_options(query,row,preview)
        results.append(row)
    if len(results)!=len(queries) or not results:
        raise ValueError('missing paired queries')
    out.mkdir(parents=True,exist_ok=True)
    (out/'checks.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in results))
    print(len(results),counts)
    for key in ('forward','port','starboard'):
        seq=[r[key] for r in results]
        print(key,Counter(q['candidate']['reason'] for q in seq),
              sum(q['baseline']['coverage'].get('unknown',0) for q in seq),
              Counter({k:sum(q['candidate'].get(k,0) for q in seq) for k in ('unknown','no_ray','weak_only','measured_pending')}),
              Counter(q['actual']['reason'] for q in seq if q['actual']))


if __name__=='__main__':
    audit(*map(Path,sys.argv[1:]))
