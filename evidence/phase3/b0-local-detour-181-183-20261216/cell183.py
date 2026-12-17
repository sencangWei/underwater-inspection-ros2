from native_fls.live_detour import *
import json,collections
run=next(Path('.local/handoff175-validation/local-b0').glob('*183'))
rows=list(map(json.loads,(run/'pilot.jsonl').read_text().splitlines()))
queries={e['map_ns']:e for e in rows if e['event']=='detour' and e['decision'] in ('right','unknown_new')}
scene=run/'config_snapshot/robot.scn'
_,baseline=read_stereo_rig(scene)
cam=ElementTree.parse(scene).find('.//sensor[@name="camera_left"]/specs')
fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
volume=ProbabilityMap(check_isolation=True)
for event in events(run,False,native=True):
 t,ch,path,_=event
 integrate(volume,event,fb)
 if ch:continue
 with np.load(path) as p:
    pos=p['body_xyz']
    if len(p['xyz']):volume.record_center(t,volume.epoch,pos)
 if t not in queries:continue
 row=queries[t]
 yaw=-row['yaw']
 drift=world_xy(yaw,np.array(row['velocity'])*[1,-1])
 grid=local_grid(volume,pos,pos+[1,0,0],frame=ODOM)
 def trace(frame,ev,arg):
    if ev=="return" and frame.f_code is probe.__code__ and arg.get("unknown"):
      f=frame.f_locals
      for n,k in np.argwhere(f["missing"]):
        idx=(*f["ij"][n],np.flatnonzero(f["body"])[k])
        point=grid["origin"]+(np.array(idx)+.5)*grid["resolution"]
        key=volume.keys(point)
        print("cell",point.round(3),*[getattr(volume,name)[key] for name in ("odds","near","weak_hits","weak_streak","sources","hit_count","pending_weak")])
    return trace
 sys.settrace(trace)
 r=probe(grid,pos,world_xy(yaw,[0.,-1.]),drift,yaw,limit=SIDE_SPEED,retreat=True,reconcile=True,damped=True,weight_isolated=True,b0_footprint=True)
 sys.settrace(None)
 print(t,row['decision'],r['reason'],r.get('no_ray'),r.get('weak_only'),r.get('measured_pending'),flush=True)
