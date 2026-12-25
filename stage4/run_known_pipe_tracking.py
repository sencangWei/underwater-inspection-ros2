"""Plan and physically track a surveyed 3D P01 route in isolated Stonefish 1.6."""

import argparse
import copy
import csv
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil
import sqlite3
import sys
from xml.etree import ElementTree as ET

import numpy as np

from known_pipe_tracking_pilot import (CONTACTS, GOAL_TOLERANCE_M, PHASE2, ROOT, certified,
                                      clearance, reference, timings)
from pipe_underpass import evaluate


HERE = Path(__file__).resolve().parent
SCENE = HERE/'config/pipe_underpass.json'
SPAWN = np.array([-5.15,0.,2.5])
PLAN_RESERVE_M = .08
SCOPE = 'known surveyed P01 geometry, explicit truth control only; not live-map, SVIn2 or H3'


def xyz(values):
    return ' '.join(f'{value:.12g}' for value in values)


def build_plan(scene):
    plan_scene=copy.deepcopy(scene)
    plan_scene['margin_m']+=PLAN_RESERVE_M
    result=evaluate(plan_scene)
    if not result['passed']:
        raise ValueError('P01 plan and fixed-depth/blocked controls did not pass with tracking reserve')
    route=result['cases']['underpass']['path_ned_m']
    offset=SPAWN-np.asarray(scene['start_ned_m'])
    return dict(scope=SCOPE,scene=scene,planner=result,planned_path_ned_m=route,
                world_offset_ned_m=offset.tolist(),plan_id=sha256(json.dumps(route).encode()).hexdigest(),
                target_time_s=timings(route),tracking_reserve_m=PLAN_RESERVE_M)


def install_fixture(world, plan):
    tree=ET.parse(world)
    root=tree.getroot()
    terrain=root.find("static[@name='seafloor'][@type='terrain']")
    pipe=root.find("static[@name='pipeline'][@type='cylinder']")
    terrain_contact=root.find("contact[@name='collision_seafloor']")
    spawn=[x for x in root.findall('include') if x.find("arg[@name='vehicle_name'][@value='bluerov2']") is not None]
    if terrain is None or pipe is None or terrain_contact is None or len(spawn)!=1:
        raise ValueError('expected Stonefish 1.6 B0 pipe, terrain, contact and robot assets')
    if not np.allclose(np.fromstring(spawn[0].find("arg[@name='xyz']").get('value'),sep=' '),SPAWN,rtol=0,atol=1e-9):
        raise ValueError('B0 frozen spawn no longer matches P01 translation')
    for node in list(root):
        if ((node.tag in ('static','animated') and node not in (pipe,terrain))
                or (node.tag=='contact' and node is not terrain_contact)):
            root.remove(node)
    scene=plan['scene']
    offset=np.asarray(plan['world_offset_ned_m'])
    a,b=(np.asarray(scene['pipe'][key])+offset for key in ('axis_start_ned_m','axis_end_ned_m'))
    pipe.set('name','p01_pipe')
    dim=pipe.find('dimensions')
    dim.set('radius',str(scene['pipe']['radius_m']))
    dim.set('height',str(math.dist(a,b)))
    transform=pipe.find('world_transform')
    transform.set('xyz',xyz((a+b)/2))
    transform.set('rpy','1.57079632679 0 0')  # rotate cylinder Z axis to East
    # Preserve hydro/visual terrain but keep its entire relief below the planner box.
    floor=terrain.find('world_transform')
    x,y,_=np.fromstring(floor.get('xyz'),sep=' ')
    max_relief=float(terrain.find('dimensions').get('height'))
    floor.set('xyz',xyz((x,y,scene['bounds_ned_m'][2][1]+offset[2]+max_relief+.65)))
    contact=copy.deepcopy(terrain_contact)
    contact.set('name','collision_known_p01_pipe')
    contact.find('second_body').set('name','p01_pipe')
    contact.find('ros_publisher').set('topic',CONTACTS[1])
    root.append(contact)
    tree.write(world,encoding='utf-8',xml_declaration=True)


def report_tracking(run, plan):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments' / 'audits'))
    from audit_hold_smoke_truth import TRUTH, bag_streams, index_samples

    events=[json.loads(line) for line in (run/'pilot.jsonl').read_text().splitlines() if line]
    start=next((row['source_ns'] for row in events if row['event']=='task_started'),None)
    finish=next((row['source_ns'] for row in events if row['event']=='known_pipe_goal_reached'),None)
    if start is None:
        return dict(scope=SCOPE,plan_id=plan['plan_id'],passed=False,failure='no admitted task start')
    if finish is None:
        finish=events[-1]['source_ns']
    reached=any(row['event']=='known_pipe_goal_reached' and row['plan_id']==plan['plan_id'] for row in events)
    raw=run/'raw'
    rows=index_samples(bag_streams(raw)[TRUTH])
    observed=sorted((t,pose) for t,pose in rows.items() if start<=t<=finish and pose.frames[0]=='world_ned')
    contacts={name:0 for name in CONTACTS}
    for f in sorted(raw.glob('*.db3')):
        with sqlite3.connect(f.resolve().as_uri()+'?mode=ro',uri=True) as conn:
            for name,count in conn.execute('SELECT t.name,COUNT(*) FROM messages AS m JOIN topics AS t '
                    'ON m.topic_id=t.id WHERE t.name IN (?,?) GROUP BY t.name',CONTACTS):
                contacts[name]+=count
    if len(observed)<2:
        return dict(scope=SCOPE,plan_id=plan['plan_id'],passed=False,failure='not enough raw recorded motion')
    stamps=np.asarray([t for t,_ in observed],dtype=np.int64)
    track=np.asarray([pose.position for _,pose in observed])-plan['world_offset_ned_m']
    path=plan['planned_path_ned_m']
    planned=np.asarray([reference(path,plan['target_time_s'],t) for t in (stamps-start)/1e9])
    cue=plan['scene']['pipe']['axis_start_ned_m'][0]
    crossed=[(p+(q-p)*(cue-p[0])/(q[0]-p[0]))[2] for p,q in zip(track,track[1:]) if p[0]<cue<=q[0]]
    safe=all(certified(plan['scene'],p,q) for p,q in zip(track,track[1:]))
    min_clearance=min(clearance(plan['scene'],p,q) for p,q in zip(track,track[1:]))
    endpoint_error=math.dist(track[-1],path[-1])
    gap=max(int(stamps[0])-start,finish-int(stamps[-1]),int(np.diff(stamps).max()))
    ok=bool(reached and safe and all(v==0 for v in contacts.values()) and crossed
            and endpoint_error<=GOAL_TOLERANCE_M and gap<=100_000_000)
    with (run/'actual_and_planned.csv').open('x',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(['source_ns','actual_n_m','actual_e_m','actual_d_m','target_n_m','target_e_m','target_d_m'])
        writer.writerows((int(t),*p,*q) for t,p,q in zip(stamps,track,planned))
    plot_track(run,plan,track)
    return dict(scope=SCOPE,feedback_source='truth',plan_id=plan['plan_id'],passed=ok,
                goal_reached_event=reached,actual_samples=len(track),max_actual_gap_ms=gap/1e6,
                endpoint_error_m=endpoint_error,actual_min_pipe_clearance_m=min_clearance,
                tracking_rmse_m=float(np.sqrt(np.square(track-planned).sum(axis=1).mean())),
                actual_pipe_crossing_depths_m=crossed,actual_segments_certified=safe,
                recorded_contact_events=contacts,actual_source='sealed raw Stonefish world_ned odometry')


def plot_track(run, plan, track):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle

    path=np.asarray(plan['planned_path_ned_m'])
    pipe=plan['scene']['pipe']
    x,_,depth=pipe['axis_start_ned_m']
    radius=pipe['radius_m']
    fig,ax=plt.subplots(figsize=(9,4.5),layout='constrained')
    ax.plot(path[:,0],path[:,2],'--',label='Computed P01 route',linewidth=2)
    ax.plot(track[:,0],track[:,2],label='Actual simulated ROV',linewidth=2)
    ax.add_patch(Circle((x,depth),radius,color='gray',alpha=.6,label='Physical pipe'))
    ax.add_patch(Circle((x,depth),radius+plan['scene']['robot_radius_m']+plan['scene']['margin_m'],
                        fill=False,linestyle=':',color='black',label='Minimum clearance envelope'))
    ax.legend(loc='upper left')
    ax.set(xlabel='P01 north (m)',ylabel='P01 depth (m)',title='Known-map truth-controlled rehearsal, not live mapping',
           xlim=(-.4,8.4),ylim=(1.3,4.0))
    ax.invert_yaxis()
    ax.grid(alpha=.2)
    fig.savefig(run/'route_and_track.png',dpi=130)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sequence',type=int,required=True)
    parser.add_argument('--domain',type=int,choices=(215,216,217,218),default=215)
    args=parser.parse_args()
    if args.sequence<=0:
        parser.error('sequence must be positive')
    out=ROOT/'evidence/phase4'/f'P01_known_pipe_tracking_{args.sequence:02d}'
    failed=out.with_name(out.name+'_failed')
    if out.exists() or failed.exists():
        parser.error('choose a new sequence to preserve original evidence')
    planned=build_plan(json.loads(SCENE.read_text()))
    sys.path.insert(0,str(PHASE2))
    import run_comparison

    def snapshot(config):
        install_fixture(config/'world.scn',planned)
        condition=config/'condition.yaml'
        settings=condition.read_text().replace('camera_profile: 480p','camera_profile: disabled_physics_probe')
        condition.write_text(settings+'known_pipe_tracking: true\n')
        (config/'known_pipe_plan.json').write_text(json.dumps(planned,indent=2)+'\n')
        for source in (Path(__file__),HERE/'known_pipe_tracking_pilot.py',HERE/'pipe_underpass.py'):
            shutil.copy2(source,config/source.name)

    os.environ['STAGE4_KNOWN_PIPE_TRACKING']='1'
    rc=run_comparison.main(['B0','truth',str(args.sequence),'--domain',str(args.domain)],
        output_dir=out,pilot_script=HERE/'known_pipe_tracking_pilot.py',snapshot_extra=snapshot,
        extra_topics=CONTACTS,headless_truth=True,wall_timeout_s=120)
    run=failed if failed.is_dir() else out
    try:
        scored=report_tracking(run,planned)
    except (ValueError,OSError,sqlite3.Error,ImportError) as error:
        scored=dict(scope=SCOPE,plan_id=planned['plan_id'],passed=False,failure=str(error))
    with (run/'tracking_score.json').open('x') as file:
        json.dump(scored,file,indent=2,allow_nan=False)
        file.write('\n')
    if not scored['passed'] and run==out:
        out.rename(failed)
        run=failed
    print(json.dumps(scored,indent=2))
    print(run)
    return int(bool(rc) or not scored['passed'])


if __name__=='__main__':
    raise SystemExit(main())
