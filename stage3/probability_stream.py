"""Streaming companion to the enriched B0 sweep. Run separately from the controller."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from scipy.ndimage import distance_transform_edt
from probability_map import ProbabilityMap, STEP_M
from stereo_rig import cloud_interval_ns


def save_grid(volume, out, *, frame="sweep_shadow"):
    state = volume.snapshot()
    occupied = state == 1
    if not occupied.any():
        return
    margin = .49 + np.sqrt(3.)*STEP_M/2
    distance = distance_transform_edt(~occupied,sampling=STEP_M).astype('f4')
    inflated = distance<=margin
    distance[occupied] = -distance_transform_edt(occupied,sampling=STEP_M)[occupied]
    distance[state==-1] = np.nan
    clearance = distance_transform_edt(np.pad(state==0,1),sampling=STEP_M)[1:-1,1:-1,1:-1]
    safe = (state==0)&(clearance>margin)
    out.mkdir(exist_ok=True,parents=True)
    tmp = out/'pending.npz'
    np.savez_compressed(tmp, state=state, origin=volume.origin, resolution=STEP_M, frame=frame,
                        safe=safe, clearance_m=.49, center_only=True, inflation_m=margin, inflated=inflated, esdf=distance,
                        log_odds=volume.odds.reshape(volume.shape).astype('f4')*.45,
                        sources=volume.sources.reshape(volume.shape), raw_sonar=volume.sonar.reshape(volume.shape), sonar=volume.sonar.reshape(volume.shape)&occupied,
                        passage=volume.passage.reshape(volume.shape),
                        weak_repeat=volume.weak_repeat.reshape(volume.shape),
                        candidate_free=volume.candidate_free.reshape(volume.shape),
                        weak_rays=volume.weak_rays.reshape(volume.shape),
                        weak_hits=volume.weak_hits.reshape(volume.shape),
                        weak_near=volume.weak_near.reshape(volume.shape),
                        near_votes=volume.near.reshape(volume.shape),
                        hit_frames=volume.hit_count.reshape(volume.shape),
                        dense_frames=volume.dense.reshape(volume.shape),
                        measured=((volume.hit_count>0)|(volume.sources>0)).reshape(volume.shape),epoch=volume.epoch,stamp=volume.last[0])
    tmp.replace(out/'grid.npz')
    stats = dict(volume.stats, candidate_free=int(volume.candidate_free.sum()), frame=frame, stamp=volume.last[0], epoch=volume.epoch,
                 resolution=STEP_M, occupied=int(occupied.sum()), free=int((state==0).sum()),
                 unknown=int((state==-1).sum()),safe=int(safe.sum()),max_clearance_m=float(clearance.max()),
                 inflated=int(inflated.sum()),sonar_cells=int((volume.sonar & occupied.ravel()).sum()),raw_sonar_cells=int(volume.sonar.sum()))
    tmp=out/'pending.json'
    tmp.write_text(json.dumps(stats,indent=2))
    tmp.replace(out/'grid.json')


def events(run, follow, *, include_body=False, live_pillar=False, native=False, fast_poll=False):
    """Read a common time horizon. A late sample or a scan without a prior fails closed."""
    folder=run/'fls_cloud'
    interval=cloud_interval_ns(run)
    seen=set()
    while True:
        if not run.exists() and run.with_name(run.name+'_failed').exists():
            run=run.with_name(run.name+'_failed')
            folder=run/'fls_cloud'
        finished=not follow or (run/'summary.json').exists()
        if not finished and not all((folder/f).exists() for f in ('status.json','sweep_shadow.jsonl')):
            time.sleep(.2)
            continue
        status=json.loads((folder/'status.json').read_text())
        log=(folder/'sweep_shadow.jsonl').read_text().splitlines(keepends=True)
        rows=[json.loads(line) for line in log if line.endswith('\n')]
        times=np.array([row['stamp'] for row in rows],dtype='i8')
        if np.any(np.diff(times)<=0):
            raise ValueError('out-of-order observer trace')
        scans=[(int(f.stem),channel,f) for channel,sub in enumerate(('fls_cloud','stereo_cloud'))
               for f in (run/sub).glob('[0-9]*.npz')]
        cutoff=status['latest']
        if not finished:
            stereo=max((t for t,k,_ in scans if k==1),default=0)
            latest=int(times[-1]) if len(times) else 0
            if live_pillar:
                # This paired writer commits each scan before its observer row.
                # Never commit past the earliest possible unpublished stereo frame.
                cutoff=min(latest,stereo+interval-1) if stereo else 0
            else:
                cutoff=min(cutoff,latest,stereo-1)
        for t,k,path in sorted(scans):
            if (t,k) in seen or t>cutoff:
                continue
            j=int(np.searchsorted(times,t,side='right'))-1
            if k==0 and (j<0 or times[j]!=t):
                raise ValueError('unmatched FLS prior')
            # In native mode the observer log is only a file-commit watermark.
            delta=np.r_[rows[j]['shift'],0.] if j>=0 and not native else np.zeros(3)
            if native and include_body:
                raise ValueError('native body poses must come from the archived scan')
            item = (t,k,path,delta)
            if include_body:
                # Observer stores the body position after applying its shift.
                yield (*item, rows[j].get('position') if k==0 else None)
            else:
                yield item
            seen.add((t,k))
        if finished:
            break
        time.sleep(.04 if live_pillar and (fast_poll or interval==500_000_000) else .2)


def integrate(volume, event, fb, fallback=None, use_fls_free=True):
    tick,channel,path,delta=event[:4]
    with np.load(path,allow_pickle=False) as packet:
        epoch=str(packet['epoch'])
        center=packet['center']+delta
        xyz=(packet['xyz']+delta).astype('f4')
        if channel==1:
            extra = {}
            if getattr(volume,'check_isolation',False) and 'intrinsics' in packet:
                extra['intrinsics'] = packet['intrinsics']
                if 'gray' in packet:
                    extra['gray'] = packet['gray']
            volume.stereo(tick,epoch,center,xyz,packet['rotation'],fb,**extra)
        else:
            weak=path.with_name('weak-'+path.stem+'.npy')
            if weak.exists():
                xyz=np.vstack((xyz,(np.load(weak)+delta).astype('f4')))
            if not use_fls_free:
                ends=np.empty((0,3))
            elif 'free_ends' in packet:
                ends=packet['free_ends']+delta
            elif fallback is not None:
                ends=fallback(tick,packet)+delta
            else:
                raise ValueError('requires FLS free endpoints or raw replay')
            volume.observe(tick,epoch,center,xyz,ends,sonar=True)
            if len(event)==5 and event[4] is not None:
                volume.record_center(tick,epoch,event[4])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    from stereo_rig import read_stereo_rig
    import xml.etree.ElementTree as ET
    scene=args.run/'config_snapshot/robot.scn'
    _,baseline=read_stereo_rig(scene)
    cam=ET.parse(scene).find('.//sensor[@name="camera_left"]/specs')
    fb=baseline*.5*int(cam.get('resolution_x'))/np.tan(np.deg2rad(.5*float(cam.get('horizontal_fov'))))
    volume=ProbabilityMap()
    saved=0
    for event in events(args.run,True,include_body=True):
        integrate(volume,event,fb)
        if event[0]-saved>=5_000_000_000:
            save_grid(volume,args.output)
            saved=event[0]
    save_grid(volume,args.output)


if __name__=='__main__':main()
