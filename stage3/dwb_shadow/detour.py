"""Read-only fixed-heading detour probe. No pilot command or map writes."""
import argparse
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import time
from xml.etree import ElementTree

import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from dwb_shadow.replay import project
from dwb_shadow.face_track import FaceTrack
from dwb_shadow.live import speed_limit
from local_passage import local_grid
from probability_stream import ProbabilityMap, events, integrate
from risk_route import search
from stereo_rig import read_stereo_rig
from rolling_motion import world_xy


def route(cells, start, goal, preferred=0):
    """Plan a candidate through uncertainty, never through an inflated hit."""
    hard = cells == 254
    gap = distance_transform_edt(~hard)
    cost = 1. + (cells == 255)*2 + 2*np.maximum(0, 4-gap)**2
    # A finite switching cost suppresses ties while preserving escape routes.
    if preferred:
        lateral = preferred*(np.arange(cells.shape[1])-start[1])
        cost[:, lateral < -2] += 1.
    cost[hard] = np.inf
    path = search(cost[:, :, None], (*start, 0), (*goal, 0))
    # Check both cells touched at diagonal corners. Insert a cardinal step
    # when necessary. A pinched diagonal cannot be part of a usable plan.
    result = []
    for x, y, _ in path:
        if result:
            a, b = result[-1]
            if a != x and b != y and (hard[a, y] or hard[x, b]):
                if hard[a, y] and hard[x, b]:
                    return []
                result.append((x, b) if hard[a, y] else (a, y))
        result.append((x, y))
    return result


def observe(grid, pos, goal, proc, odom, preferred=0):
    origin = grid['origin'][:2]
    start, end = np.floor((np.array([pos[:2], goal[:2]])-origin)*10).astype(int)
    cells = project(grid, pos)
    if np.any(end >= cells.shape) or np.any(end < 0):
        raise ValueError('goal outside crop')
    path = route(cells, start, end, preferred)
    row = dict(stamp=grid['stamp'], start=start.tolist(), goal=end.tolist(),
               direct_blocked=bool((cells[start[0]:end[0]+1,start[1]] == 254).any()),
               path=[[int(x),int(y)] for x,y in path], status='NO_ROUTE')
    if not path:
        return row, cells
    row['unknown'] = sum(int(cells[p] == 255) for p in path)
    row['offset_m'] = float(max((y-start[1] for x,y in path),key=abs)*.1)
    if not odom or odom['epoch'] != grid['epoch'] or abs(odom['tick']-grid['stamp']) > 500_000_000:
        row['status'] = 'NO_CURRENT_ODOM'
        return row, cells
    yaw = -odom['yaw']
    vel = np.array(odom['vel'])*[1,-1]
    if abs(yaw) > .05 or np.linalg.norm(vel) > .06 or not np.isfinite([yaw,*vel]).all():
        row['status'] = 'OFF_AXIS'
        return row, cells
    # Shift the plugin's fixed window forward so it includes the remote goal.
    lo = start-[13,40]
    window = np.full((80,80),254,'u1')
    a, b = np.maximum(lo,0), np.minimum(lo+80,cells.shape)
    window[a[0]-lo[0]:b[0]-lo[0],a[1]-lo[1]:b[1]-lo[1]] = cells[a[0]:b[0],a[1]:b[1]]
    window[window == 255] = 180
    xy = pos[:2]-origin-.1*lo-4
    ref = (np.array(path[:9])-lo+.5)*.1-4
    key = 'live_'+str(grid['stamp'])
    fields = [key,80,80,.1,-4,-4,*xy,len(ref),yaw,*vel,*ref.ravel(),*window.T.ravel()]
    proc.stdin.write(' '.join(map(str,fields))+'\n')
    proc.stdin.flush()
    if not select.select([proc.stdout],[],[],2)[0]:
        raise TimeoutError('shadow DWB')
    reply = proc.stdout.readline().split()
    if reply[:2] != ['RESULT',key]:
        raise RuntimeError('shadow DWB response mismatch')
    row['status'] = reply[2]
    if reply[2]=='OK':
        x,y,w,ms = map(float,reply[3:])
        v = world_xy(yaw,[x,y])
        if not np.isfinite([x,y,w,ms]).all() or abs(w)>1e-6 or np.linalg.norm(v)>.050001:
            raise ValueError('invalid DWB velocity')
        drift=world_xy(yaw,vel)
        check={}
        cap=speed_limit(grid,pos,v,drift,yaw=yaw,diagnostics=check)
        row.update(v_xy=v.tolist(),ms=ms,yaw=yaw,drift=drift.tolist(),cap=cap,near_field=check)
    return row, cells


def run_shadow(run, out, proc, follow):
    scene = run/'config_snapshot/robot.scn'
    _,baseline = read_stereo_rig(scene)
    cam = ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb = baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    volume = ProbabilityMap()
    tracker = FaceTrack()
    goal = None
    last = 0
    preferred = 0
    with (out/'detour.jsonl').open('x',buffering=1) as log:
        for event in events(run,follow,include_body=True,live_pillar=True):
            shift = event[3]
            event = tracker.correct(event)
            integrate(volume,event,fb)
            tick,channel,_,_,body = event
            if channel or body is None or tick-last<500_000_000 or not volume.stats['stereo_frames']:
                continue
            if tracker.lost:
                raise RuntimeError('frontal reference lost')
            if goal is None:
                goal = body-shift+[5.6,0.,0.]
            last = tick
            before = time.monotonic()
            grid = local_grid(volume,body,goal+shift)
            state = run/'dwb_state.json'
            odom = json.loads(state.read_text()) if follow and state.exists() else None
            row,cells = observe(grid,body,goal+shift,proc,odom,preferred)
            row['preferred'] = preferred
            if row['status']=='OK' and row['direct_blocked'] and abs(row['offset_m'])>.3:
                preferred = int(np.sign(row['offset_m']))
            elif not row['direct_blocked'] or not row['path']:
                preferred = 0
            row.update(compute_ms=1000*(time.monotonic()-before), online=follow and not (run/'summary.json').exists())
            log.write(json.dumps(row,allow_nan=False)+'\n')
            np.save(out/f'{tick}.npy',cells)


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--follow',action='store_true')
    args = parser.parse_args()
    args.out.mkdir()
    config = args.run/'config_snapshot'
    if not (config/'b0_face_track').exists():
        parser.error('requires B0 frontal reference')
    with subprocess.Popen([config/'dwb_probe','--ros-args','--params-file',HERE/'humble.yaml','-p','FollowPath.min_vel_x:=0.0','--log-level','fatal'],
                          stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,
                          env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='215')) as proc:
        run_shadow(args.run,args.out,proc,args.follow)
