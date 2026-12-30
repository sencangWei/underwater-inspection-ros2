"""Offline Stonefish validation. No truth feedback, scale or fitted SE(3) alignment."""
from bisect import bisect_right
from collections import Counter
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import struct
import sys


def stamp(buf):
    s, ns = struct.unpack_from('<iI', buf, 4)
    return s*10**9+ns


def align(offset, size):
    return 4+(offset-4+size-1)//size*size


def payload(buf, strings):
    pos = 12
    for _ in range(strings):
        pos = align(pos,4)
        pos += 4+struct.unpack_from('<I',buf,pos)[0]
    return align(pos,8)


def odom(buf):
    x,y,z,i,j,k,w = struct.unpack_from('<7d',buf,payload(buf,2))
    return x,y,z,math.atan2(2*(i*j+w*k),1-2*(j*j+k*k))


def stats(v):
    s = sorted(v)
    return dict(n=len(s), rms=math.sqrt(sum(x*x for x in v)/len(v)),
                p95=s[math.ceil(.95*len(s))-1], peak=max(s), end=v[-1])


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def evaluate(name):
    out = Path(os.environ['ie'])/name
    run = Path(os.environ['f']+'navclip_'+name)
    if not run.exists():
        run = Path(str(run)+'_failed')
    assert (run/'summary.json').is_file(), f'wait for the recorder and runner to close {name}'
    meta = json.loads((run/'summary.json').read_text())
    events = {x['event']:x['source_ns'] for x in map(json.loads,(run/'pilot.jsonl').read_text().splitlines())}
    start, release = events['run_started'], events['air_release']
    end=events.get('entry_end',events.get('task_finished'))
    assert end and ('entry_end' in events or events['run_finished']>=end)
    assert start < release <= events['release_ack'] < end and 'run_failed' not in events
    log = (run/'run.log').read_text(errors='replace')
    config = run/'config_snapshot'
    flow = float(re.search(r'entry_current: (.*)',(config/'condition.yaml').read_text())[1])
    dry = re.search(r'B0_ENTRY_DRY\] frame_ns=(\d+) samples=(\d+) warm=(\d+) bg=(.+) ba=(.+)',log)
    ready = re.search(r'B0_ENTRY_READY\] (.*)',log)
    data = dict(run=name, flow=flow, official_mission_pass=meta['completed'],
                runner_note=meta.get('failure'), duration_s=(end-release)*1e-9,
                sha=meta['svin2_sha256'], pressure_factors=log.count('[STAGE2_DEPTH_FACTOR]'),
                sonar_evidence=log.count('[STAGE2_SONAR_FACTOR]'),
                bad_reference='B0_C_REFERENCE_INVALID' in log,
                config={k:digest(config/k) for k in ('svin2-application.yaml','robot.scn')})
    assert data['sha']==(out/'program.txt').read_text().split()[0]
    if (out/'runtime').exists():
        data['live_sha_confirmed']=data['sha'] in (out/'runtime').read_text()
    def clean_robot(path):
        xml=path.read_text()
        return re.sub(r'/home/awei/underwater-inspection-ros2/evidence/phase3/[^/]+/config_snapshot/', '', xml)
    baseline=Path(os.environ['f']+'navclip_img1230a/config_snapshot')
    assert clean_robot(config/'robot.scn')==clean_robot(baseline/'robot.scn')
    assert data['config']['svin2-application.yaml']==digest(baseline/'svin2-application.yaml')
    assert 'highlight_limit=8 before_histogram' in log and 'Set Clahe Params 5 8' in log
    if dry:
        data.update(calibration_before_release_s=(release-int(dry[1]))/1e9,
                    dry_samples=int(dry[2]),warm=int(dry[3]),
                    bg=list(map(float,dry[4].split())),ba=list(map(float,dry[5].split())))
    if ready:
        assert dry and int(dry[1])<release and log.count('[B0_ENTRY_READY]')==1
        line=ready[1]
        info={x.split('=')[0]:float(x.split('=')[1]) for x in line.split(' g=')[0].split()}
        anchor=int(info['frame_ns'])
        assert release < info['first_ns'] < anchor and info['tracks']>=15
        v=list(map(float,line.split(' v=')[1].split(' q=')[0].split()))
        data.update(info, gravity=list(map(float,line.split(' g=')[1].split(' v=')[0].split())),
                    solve_s=(anchor-release)/1e9, window_s=(anchor-info['first_ns'])/1e9,
                    initial_velocity_ned=[v[0],-v[1],-v[2]])
    else:
        old=re.search(r'initialized_from_supported_stationary frame_ns=(\d+)',log)
        anchor=int(old[1]) if old else None
        data.update(solve_s=(anchor-release)/1e9 if anchor else None)

    bag=run/'raw'
    assert (bag/'metadata.yaml').is_file() and not list(bag.glob('*.db3-*'))
    db=sqlite3.connect((bag/'raw_0.db3').as_uri()+'?mode=ro&immutable=1', uri=True)
    def read(topic):
        return [b for b, in db.execute('select data from messages where topic_id='
                '(select id from topics where name=?) order by id',(topic,))]
    truth={stamp(b):odom(b) for b in read('/bluerov2/odometry')}
    gt=sorted(truth)
    def at(t):
        if t in truth:
            return truth[t]
        j=bisect_right(gt,t)
        assert 0<j<len(gt)
        a,b=gt[j-1:j+1]
        assert b-a<=30_000_000
        return tuple(x+(y-x)*(t-a)/(b-a) for x,y in zip(truth[a],truth[b]))
    native={stamp(b):odom(b) for b in read('/stage2_vio/okvis_odometry')}
    fb={stamp(b):odom(b) for b in read('/stage2/feedback/odometry')}
    pressure={stamp(b):struct.unpack_from('<d',b,payload(b,1))[0]/(1031*9.81)
              for b in read('/bluerov2/pressure')}
    def frequency(topic):
        times=sorted({stamp(b) for b in read(topic) if release<=stamp(b)<=end})
        return [(len(times)-1)*1e9/(times[-1]-times[0]),len(times),max(b-a for a,b in zip(times,times[1:]))/1e6]
    data.update(imu_hz_n_gap=frequency('/bluerov2/imu'),
                left_info_hz_n_gap=frequency('/stage3/stereo/left/camera_info'),
                right_info_hz_n_gap=frequency('/stage3/stereo/right/camera_info'))
    applied = [struct.unpack_from('<3d',b,4) for b in read('/stage1_sim/current_velocity_applied')]
    assert applied and all(math.dist(v,(0.,flow,0.))<1e-6 for v in applied[-100:])
    data['current_samples']=len(applied)
    data['pressure_hz'] = frequency('/bluerov2/pressure')[0]
    db.close()
    if 'task_started' in events:
        data['task_s']=(events['task_started']-release)/1e9
        data['losses']=meta['tracking_loss_count']
        data['stick_duration_s']=(events['stick_release']-events['stick_press'])/1e9
        data['manual_delta_ned_m']=[b-a for a,b in zip(at(events['stick_press'])[:3],at(events['stick_release'])[:3])]
        data['post_release_drift_cm']=100*math.dist(at(events['stick_release'])[:2],at(end)[:2])
        data['post_release_drift_s']=(end-events['stick_release'])/1e9
    unseal=next(t for t in gt if t>=release and truth[t][2]>=0)
    data.update(water_s=(unseal-release)/1e9,release_ned=at(release)[:3],
                final_ned=at(end)[:3], excursion_cm=100*math.dist(at(release)[:2],at(end)[:2]),
                peak_depth_m=max(truth[t][2] for t in gt if release<=t<=end))
    statuses=[r for r in map(json.loads,(run/'feedback.jsonl').read_text().splitlines())
              if r['event']=='snapshot' and r.get('source_clock_ns') is not None
              and r['source_clock_ns']<=end and r['reason']!='clock_wall_expired']
    good=[r for r in statuses if r.get('horizontal_valid') and r.get('odometry_published')]
    if not good or not fb or not native:
        data.update(valid=False)
        (out/'metrics.json').write_text(json.dumps(data,indent=2))
        print(name,'NO valid feedback')
        return
    # The existing adapter chooses the first published local frame as its
    # xy/yaw origin. Compare in that physical frame, without a path fit.
    zero=min(fb)
    g0=at(zero)
    c,s=math.cos(g0[3]),math.sin(g0[3])
    data.update(valid=True, first_feedback_s=(zero-release)/1e9,
                first_feedback_depth=g0[2], first_native_s=(min(native)-release)/1e9,
                post_validity=Counter(r['reason'] for r in statuses[statuses.index(good[0]):]),
                pre_origin_xy_cm=100*math.dist(at(release)[:2],g0[:2]))
    if ready:
        h=20_000_000
        vel=[(b-a)/.04 for a,b in zip(at(anchor-h)[:3],at(anchor+h)[:3])]
        data.update(true_velocity_ned=vel,velocity_err_cm_s=100*math.dist(data['initial_velocity_ned'],vel),
                    seed_depth_err_cm=100*abs(info['depth']-at(anchor)[2]))
    datum=good[0].get('pressure_datum_ns')
    if datum in pressure:
        data.update(datum_lag_ms=(zero-datum)/1e6,
                    datum_raw_bias_cm=100*(pressure[datum]-at(datum)[2]),
                    datum_motion_cm=100*(g0[2]-at(datum)[2]),
                    datum_offset_cm=100*(fb[zero][2]-g0[2]),
                    datum_matches=abs(pressure[datum]-fb[zero][2])<1e-6)
    lo=max(unseal,zero)
    times=sorted(t for t in fb if lo<=t<=end)
    if not times:
        raise ValueError('no wet feedback')
    age=[(r['source_clock_ns']-r['source_ns'])/1e6 for r in good if lo<=r['source_ns']<=end]
    rows=[]
    for t in times:
        x,y,z,yaw=at(t)
        a,b,d,heading=fb[t]
        dx,dy=x-g0[0],y-g0[1]
        rows.append(dict(ns=t,s=(t-release)/1e9,truth_n=x,truth_e=y,truth_d=z,
                         est_n=g0[0]+c*a-s*b,est_e=g0[1]+s*a+c*b,est_d=d,
                         xy_cm=100*math.hypot(c*a-s*b-dx,s*a+c*b-dy),z_cm=100*abs(d-z),
                         yaw_deg=abs(math.degrees(math.remainder(heading-yaw+g0[3],2*math.pi)))))
    data['origin_as_release_xy_cm']=stats([100*math.hypot(r['est_n']-g0[0]+at(release)[0]-r['truth_n'],
                                             r['est_e']-g0[1]+at(release)[1]-r['truth_e']) for r in rows])
    if 'stick_press' in events:
        data['stick_start_s']=(events['stick_press']-release)/1e9
        data['stick_stop_s']=(events['stick_release']-release)/1e9
        data['motion_xy_cm']=stats([r['xy_cm'] for r in rows if events['stick_press']<=r['ns']<=events['stick_release']])
        data['hold_xy_cm']=stats([r['xy_cm'] for r in rows if r['ns']>events['stick_release']])
    with (out/'trajectory.csv').open('w',newline='') as file:
        csvout=csv.DictWriter(file,fieldnames=list(rows[0]))
        csvout.writeheader()
        csvout.writerows(rows)
    data.update({key:stats([r[key] for r in rows]) for key in ('xy_cm','z_cm','yaw_deg')})
    data.update(age_ms=stats(age), max_gap_ms=max(b-a for a,b in zip(times,times[1:]))/1e6,
                end_gap_ms=(end-times[-1])/1e6, scored_s=(times[-1]-times[0])/1e9,
                raw_pressure_cm=stats([100*abs(pressure[t]-at(t)[2]) for t in sorted(pressure) if lo<=t<=end]))
    if ready:
        # Separate check of native position relative to the wet solve,
        # directly using the dry cradle axes (no heading registration).
        native_times=sorted(t for t in native if anchor<=t<=end)
        x0,y0,_,_=at(anchor)
        data['native_xy_cm']=stats([100*math.hypot(native[t][0]+x0-at(t)[0],
                                    -native[t][1]+y0-at(t)[1]) for t in native_times])
        data['native_z_cm']=stats([100*abs(info['depth']-native[t][2]-at(t)[2]) for t in native_times])
    (out/'metrics.json').write_text(json.dumps(data,indent=2)+'\n')
    print(name,'t,valid,v,xy95,max,z95,native95,age95,maxgap:',*[round(k,4)for k in [
        data['solve_s'],data['first_feedback_s'],data.get('velocity_err_cm_s',-1),data['xy_cm']['p95'],
        data['xy_cm']['peak'],data['z_cm']['p95'],data.get('native_xy_cm',{}).get('p95',-1),
        data['age_ms']['p95'],data['max_gap_ms']]],data['post_validity'])


if __name__=='__main__':
    for run in sys.argv[1:]:
        evaluate(run)
