"""Track one certified, known P01 route with the isolated truth pilot."""

import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np

from pipe_underpass import segment_to_segment


ROOT = Path(__file__).resolve().parents[1]
PHASE2 = ROOT/'evidence/phase2/stage2-acceptance-20261208'
CONTACTS = ('/inspection/contact/seafloor', '/inspection/contact/p01_pipe')
MAX_SPEED_MPS = .17
GOAL_TOLERANCE_M = .16
GUARD_DATUM_MARGIN_M = .02


def clearance(scene, a, b):
    pipe = scene['pipe']
    return (segment_to_segment(a,b,pipe['axis_start_ned_m'],pipe['axis_end_ned_m'])
            - pipe['radius_m'] - scene['robot_radius_m'])


def certified(scene, a, b, reserve=0.):
    margin = scene['margin_m']+reserve
    inset = scene['robot_radius_m']+margin
    return (all(lo+inset <= value <= hi-inset for point in (a,b)
                for value,(lo,hi) in zip(point,scene['bounds_ned_m']))
            and clearance(scene,a,b) > margin)


def timings(path):
    stamps = [0.]
    for a,b in zip(path,path[1:]):
        # Cosine easing has bounded maximum speed and zero velocity at corners.
        stamps.append(stamps[-1]+math.pi*math.dist(a,b)/(2*MAX_SPEED_MPS))
    return stamps


def reference(path, stamps, elapsed):
    points = np.asarray(path,dtype=float)
    i = min(len(stamps)-2,max(0,int(np.searchsorted(stamps,elapsed,side='right'))-1))
    frac = np.clip((elapsed-stamps[i])/(stamps[i+1]-stamps[i]),0.,1.)
    return points[i]+(.5-.5*math.cos(math.pi*frac))*(points[i+1]-points[i])


def main():
    if os.environ.get('STAGE4_KNOWN_PIPE_TRACKING') != '1':
        raise SystemExit('use the isolated known P01 truth-only runner')
    sys.path.insert(0,str(PHASE2))
    import pilot as base
    from visualization_msgs.msg import Marker

    class KnownPipePilot(base.Pilot):
        def __init__(self,args,trace):
            if args.feedback_source != 'truth' or args.resume_bench_task:
                raise ValueError('known P01 only allows isolated truth, without automatic resumption')
            record=json.loads((args.config/'known_pipe_plan.json').read_text())
            self.scene=record['scene']
            self.path=record['planned_path_ned_m']
            self.identity=record['plan_id']
            self.stamps=timings(self.path)
            self.start=np.asarray(self.scene['start_ned_m'])
            self.depth_offset=record['world_offset_ned_m'][2]
            self.previous=None
            self.last_pose_stamp=0
            self.last_track_tick=0
            self.final_ok=False
            base.reference = self.route_reference
            base.TASK_SECONDS = self.stamps[-1]+5.
            super().__init__(args,trace)
            for topic in CONTACTS:
                self.create_subscription(Marker,topic,lambda msg,key=topic: self.abort('scene_contact',topic=key),10)

        def route_reference(self, _anchor, elapsed):
            plan_point=reference(self.path,self.stamps,elapsed)
            x,y=plan_point[:2]-self.start[:2]
            return np.array([x,y,plan_point[2]+self.depth_offset,0.])

        def abort(self, reason, **fields):
            if self.exit_code is None:
                self.send()
                self.report('run_failed',reason=reason,plan_id=self.identity,**fields)
                self.exit_code=2

        def step(self):
            if self.exit_code is not None:
                return
            if self.anchor is not None and self.started is not None and self.finished is None:
                if self.bad_clock or time.monotonic()-self.wall_tick>.5:
                    return self.abort('clock_stale_or_regressed')
                sample=self.admitted()
                depth=self.pressure
                if (sample is None or not 0<=self.tick-sample[2]<=250_000_000 or depth is None
                        or not 0<=self.tick-depth[0]<=base.DEPTH_AGE_NS or time.monotonic()-depth[2]>.5):
                    return self.abort('truth_feedback_or_depth_expired')
                pose,velocity,source_ns=sample
                p=np.array([pose[0]+self.start[0],pose[1]+self.start[1],pose[2]-self.depth_offset])
                if self.previous is None and math.dist(p,self.path[0])>.08:
                    return self.abort('truth_start_not_in_frozen_fixture',position_ned_m=p.tolist())
                elapsed=(self.tick-self.started)/base.NS
                target=reference(self.path,self.stamps,elapsed)
                if (not certified(self.scene,self.previous if self.previous is not None else p,p,GUARD_DATUM_MARGIN_M)
                        or not certified(self.scene,p,target,GUARD_DATUM_MARGIN_M)):
                    return self.abort('uncertified_tracking_segment',position_ned_m=p.tolist(),target_ned_m=target.tolist())
                if source_ns != self.last_pose_stamp:
                    self.previous=p
                    self.last_pose_stamp=source_ns
                distance=math.dist(p,self.path[-1])
                if self.tick-self.last_track_tick>=100_000_000:
                    self.last_track_tick=self.tick
                    self.report('known_pipe_tracking',plan_id=self.identity,target_ned_m=target.tolist(),
                                actual_ned_m=p.tolist(),goal_distance_m=distance,actual_pose_source_ns=source_ns)
                if elapsed>=base.TASK_SECONDS and not self.final_ok:
                    if distance>GOAL_TOLERANCE_M or np.linalg.norm(velocity[:3])>.06:
                        return self.abort('goal_not_reached_or_settled',final_error_m=distance)
                    self.final_ok=True
                    self.report('known_pipe_goal_reached',plan_id=self.identity,final_error_m=distance)
            return super().step()

    base.Pilot=KnownPipePilot
    return base.main()


if __name__=='__main__':
    raise SystemExit(main())
