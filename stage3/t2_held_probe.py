"""Observe the real pilot readiness inputs without releasing the T2 fixture."""

import os
import sys
import time

from contour_survey_reference import PHASE2


OBSERVE_UNTIL_S = 24
FIRST_RELEASE_S = 6
RELEASE_DEADLINE_S = 15
REQUIRED_CONTIGUOUS_NS = 750_000_000


def main():
    if os.environ.get('STAGE3_T2_HELD_PROBE') != '1' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('use the isolated T2 held-probe runner')
    sys.path.insert(0, str(PHASE2))
    import pilot
    from std_srvs.srv import Trigger

    class HeldPilot(pilot.Pilot):
        def __init__(self, args, trace):
            super().__init__(args, trace)
            self.reached_gate = None
            self.longest_startup_ns = 0
            self.observation_started = False

        def send(self, *args):
            raise RuntimeError('held probe must never publish a wrench')

        def step(self):
            if self.exit_code is not None or not self.tick:
                return
            now = time.monotonic()
            if self.bad_clock or now-self.wall_tick > .5:
                self.report('run_failed', reason='clock_stale_or_regressed')
                self.exit_code = 2
                return
            if self.first is None:
                self.first = self.tick
                self.report('run_started', mode='fixture_retained_no_motion')
            if self.tick == self.prev:
                return
            self.prev = self.tick
            elapsed = self.tick-self.first
            if self.current_future is None and self.currents.service_is_ready():
                self.current_future = self.currents.call_async(Trigger.Request())
            current = bool(self.current_future and self.current_future.done()
                           and self.current_future.result().success)
            sample = self.admitted()
            depth = self.pressure
            fresh_depth = bool(depth and 0 <= self.tick-depth[0] <= pilot.DEPTH_AGE_NS and now-depth[2] <= .5)
            eligible = current and sample is not None and fresh_depth
            if eligible:
                self.qualified_since = self.qualified_since or self.tick
            else:
                self.qualified_since = None
            contiguous = self.tick-self.qualified_since if self.qualified_since is not None else 0
            if elapsed <= RELEASE_DEADLINE_S*pilot.NS:
                self.longest_startup_ns = max(self.longest_startup_ns, contiguous)
                if (self.reached_gate is None and self.support.service_is_ready()
                        and elapsed >= FIRST_RELEASE_S*pilot.NS and contiguous >= REQUIRED_CONTIGUOUS_NS):
                    self.reached_gate = self.tick
                    self.report('would_qualify_without_releasing', qualified_since_ns=self.qualified_since)
            if not self.observation_started and elapsed >= FIRST_RELEASE_S*pilot.NS:
                self.observation_started = True
                self.report('task_started', mode='held_probe_no_motion')
            if self.observation_started:
                self.report('readiness_sample', horizontal=sample is not None, depth=fresh_depth,
                            current_ack=current, eligible=eligible, contiguous_ns=contiguous)
            if elapsed >= OBSERVE_UNTIL_S*pilot.NS:
                self.report('support_retained', reason='no_release_request_in_held_probe')
                fields = dict(task_reference_completed=True, loss_count=0, recovery_count=0,
                              longest_startup_contiguous_ns=self.longest_startup_ns,
                              would_qualify_ns=self.reached_gate)
                self.report('task_finished', **fields)
                self.report('run_finished', **fields)
                self.exit_code = 0

    pilot.Pilot = HeldPilot
    return pilot.main()


if __name__ == '__main__':
    raise SystemExit(main())
