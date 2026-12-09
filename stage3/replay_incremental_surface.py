"""Causal stereo surface updates from admitted, source-stamped B0 keyframes.

Predecoding the bag does not grant the mapper future observations. The
incremental accumulator accepts one new view per step and a point first enters
a published snapshot when at least two other views have corroborated it.
"""

import argparse
import json
from pathlib import Path
import sqlite3
from time import perf_counter

import cv2
import numpy as np

from local_mapping_odom import ODOM
from reconstruct_stereo_surface import (MIN_SUPPORTS, PATCH_STEP_PX, cloud_xyz,
                                        eligible_pair, map_from_views, merge_surfaces,
                                        patch_faces, read_poses, read_views, view_support)
from collections import Counter


class Candidate:
    def __init__(self, view):
        v,u=np.mgrid[0:view.depth.shape[0]:PATCH_STEP_PX,0:view.depth.shape[1]:PATCH_STEP_PX]
        z=view.depth[v,u]
        good=z>0
        self.view=view
        self.u,self.v=u[good],v[good]
        self.grid_shape=z.shape
        self.cells=np.flatnonzero(good.ravel())
        self.xyz=view.rotation.apply(cloud_xyz(z[good],self.u,self.v,view.k))+view.center
        self.rgb=view.rgb[self.v,self.u]
        self.votes=np.zeros(len(self.xyz),dtype=np.uint16)
        self.first_confirmation=np.zeros(len(self.xyz),dtype=np.int64)

    def vote(self, observer, baseline, now):
        self.votes+=view_support(self.xyz,self.u,self.v,self.view,observer,self.view.k[0]*baseline)
        ready=(self.votes>=MIN_SUPPORTS)&(self.first_confirmation==0)
        self.first_confirmation[ready]=now
        return int(np.count_nonzero(ready))


class IncrementalSurface:
    def __init__(self, baseline):
        self.baseline=baseline
        self.views=[]
        self.max_tick=0
        self.epoch=None

    def add(self, view):
        if view.tick<=self.max_tick:
            raise ValueError('must add views in strictly increasing source time')
        if self.epoch is not None and view.epoch!=self.epoch:
            raise ValueError('start a new map for a new local odometry epoch')
        new=Candidate(view)
        n=0
        for old in self.views:
            if eligible_pair(old.view,view):
                n+=old.vote(view,self.baseline,view.tick)
                n+=new.vote(old.view,self.baseline,view.tick)
        self.views.append(new)
        self.epoch=view.epoch
        self.max_tick=view.tick
        return n

    def snapshot(self):
        chunks,rgb,support,patches=[],[],[],[]
        off=0
        for item in self.views:
            ok=item.first_confirmation>0
            if not np.any(ok):
                continue
            a=item.xyz[ok]
            grid=np.full(item.grid_shape,-1,dtype=np.int32)
            grid.ravel()[item.cells[ok]]=np.arange(len(a),dtype=np.int32)
            patches.append(patch_faces(grid,a)+off)
            chunks.append(a)
            rgb.append(item.rgb[ok])
            support.append(item.votes[ok])
            off+=len(a)
        if not off:
            return merge_surfaces(np.empty((0,3)),None,None,None)
        return merge_surfaces(np.concatenate(chunks),np.concatenate(rgb),np.concatenate(support),
                              np.concatenate(patches))

    def lag_statistics(self):
        delay=np.concatenate([x.first_confirmation[x.first_confirmation>0]-x.view.tick for x in self.views])/1e9
        return dict(confirmed_samples=len(delay),median_s=float(np.median(delay)),p95_s=float(np.percentile(delay,95)),
                    maximum_s=float(np.max(delay))) if len(delay) else dict(confirmed_samples=0)


def replay(frames, baseline, output, anchor, step_s):
    mapper=IncrementalSurface(baseline)
    snap_dir=output/'snapshots'
    snap_dir.mkdir()
    timeline=[]
    trace=[]
    deadline=0
    final=None
    for i,view in enumerate(frames):
        t0=perf_counter()
        additions=mapper.add(view)
        record=dict(tick_ns=view.tick, newly_confirmed=additions, add_wall_ms=(perf_counter()-t0)*1e3)
        if view.tick>=deadline or i==len(frames)-1:
            t1=perf_counter()
            final=mapper.snapshot()
            record['snapshot_wall_ms']=(perf_counter()-t1)*1e3
            path=snap_dir/f'{len(timeline):03d}.npz'
            path_relative=str(path.relative_to(output))
            np.savez_compressed(path,**final,anchor_tick_ns=anchor,frame=ODOM,tick_ns=view.tick,
                                path_xyz=np.stack([x.view.center for x in mapper.views]))
            timeline.append(dict(tick_ns=view.tick,seconds=(view.tick-frames[0].tick)/1e9,
                                 vertices=len(final['xyz']),triangles=len(final['faces']),file=path_relative))
            deadline=view.tick+round(step_s*1e9)
        trace.append(record)
    if final is None or not len(final['xyz']):
        raise RuntimeError('no measured surface could be confirmed')
    # Verification only: the frozen bidirectional batch over exactly these
    # same views should equal the last incremental snapshot element for element.
    batch=map_from_views(frames,baseline,True,{})
    same={k:bool(np.array_equal(final[k],batch[k])) for k in batch}
    if not all(same.values()):
        raise AssertionError(f'incremental and batch disagree: {same}')
    np.savez_compressed(output/'stereo_surface.npz',**final,anchor_tick_ns=anchor,frame=ODOM)
    (output/'timing.jsonl').write_text(''.join(json.dumps(s)+'\n' for s in trace))
    return dict(snapshots=timeline,keyframe_count=len(trace),same_as_frozen_batch=same,
                confirmation_lag=mapper.lag_statistics(),
                add_kernel_median_ms=float(np.median([s['add_wall_ms'] for s in trace])),
                add_kernel_p95_ms=float(np.percentile([s['add_wall_ms'] for s in trace],95)),
                snapshot_kernel_p95_ms=float(np.percentile([s['snapshot_wall_ms'] for s in trace if 'snapshot_wall_ms' in s],95)))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('source_run',type=Path)
    ap.add_argument('output',type=Path)
    ap.add_argument('--sample-step',type=float,default=2.)
    ap.add_argument('--through-tick',type=int,help='only replay the pre-abort prefix of a failed capture')
    args=ap.parse_args()
    if not np.isfinite(args.sample_step) or args.sample_step<=0:
        ap.error('sample-step must be a positive number of source-clock seconds')
    src=args.source_run.resolve()
    (raw,)=(src/'raw').glob('*.db3')
    args.output.mkdir(parents=True,exist_ok=False)
    cv2.setNumThreads(2)
    t0=perf_counter()
    with sqlite3.connect(f'{raw.as_uri()}?mode=ro',uri=True) as db:
        poses=read_poses(db)
        if args.through_tick is not None:
            poses={tick:state for tick,state in poses.items() if tick<=args.through_tick}
        views,base=read_views(db,poses,src/'config_snapshot/robot.scn',Counter())
    t1=perf_counter()
    if len(views)<3:
        raise RuntimeError('at least three admitted stereo keyframes are needed')
    summary=replay(views,base,args.output,min(poses),args.sample_step)
    summary.update(source_run=str(src),read_and_stereo_preparation_s=t1-t0,
                   truth_role='not read',snapshot_sample_step_s=args.sample_step,replay_cutoff_tick_ns=args.through_tick,
                   time_scope='source chronological causal replay; processing timings are offline, not DDS/vehicle end to end')
    (args.output/'incremental.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='snapshots'},indent=2))


if __name__=='__main__':
    main()
