"""Replanner state transitions with deterministic Nav2 replies and live grids."""
from types import SimpleNamespace as NS
import time

import numpy as np
import pytest

pytest.importorskip('nav2_msgs')
from live_nav2_replanner import LiveNav2Replanner


class Probe(LiveNav2Replanner):
    def __init__(self, source='prob'):
        self.args = NS(clearance=.55, no_live_overlay=False, live_3d_slab=source == 'slab',
                       slab_pose_ignore_radius=0., replan_period=0.)
        self.base = np.zeros((60, 80), np.int8)
        self.res, self.origin = .1, (0., 0.)
        self.pose, self.goal = (1.05, 2.05), (6.05, 2.05)
        self.current_path = [self.pose, self.goal]
        self.current_path_z = self.volume = self.planner3d = None
        self.goal_future = self.result_future = None
        self.pending_goal = self.goal
        self.pending_start = self.pose
        self.goal_dwell_since = self.want_since = None
        self.last_map_pub = self.last_path_pub = self.last_request = 0.
        self.pose_wall = self.prob_wall = self.live_wall = self.slab_wall = time.monotonic()
        self.grid = np.zeros_like(self.base)
        self.prob = self.live = self.slab_confirmed = None
        if source == 'prob':
            self.prob = (*self.origin, self.res, self.grid)
        elif source == 'slab':
            self.grid = self.slab_confirmed = self.grid.astype(bool)
        else:
            self.live = (*self.origin, self.res, self.grid)
        self.client = NS(server_is_ready=lambda: True)
        self.paths, self.requests = [], []
        self.depth_profile_3d = dict(certified=False, uncertified_segments=0)
        self.hold_reason = None

    def _event(self, *args, **kwargs):
        pass

    def poll_goal_override(self):
        pass

    def process_octomap_slab(self, now):
        pass

    def publish_map(self, grid):
        pass

    def publish_path(self):
        self.paths.append(list(self.current_path))

    def send_request(self, start, path_valid):
        self.requests.append(start)

    def reply(self, status):
        poses = [NS(pose=NS(position=NS(x=x, y=y))) for x, y in [self.pose, self.goal]]
        result = NS(status=status, result=NS(path=NS(poses=poses)))
        self.result_future = NS(done=lambda: True, result=lambda: result)
        self.tick()


@pytest.mark.parametrize('source', ['prob', 'slab', 'grid'])
def test_live_obstacles_survive_failures_and_late_success(source):
    r = Probe(source)
    r.grid[18:23, 30:35] = 100
    for status in [6, 6, 6, 4]:
        r.reply(status)
        assert np.count_nonzero(r.combined()) == 25
    assert r.paths and not any(r.paths)
    r.grid[:] = 0
    r.reply(4)
    assert r.paths[-1] == [r.pose, r.goal]


@pytest.mark.parametrize('fault', ['stale', 'pose', 'start', 'goal', 'depth', 'changed_goal'])
def test_hold_instead_of_publishing_unsafe_result(fault):
    r = Probe()
    if fault == 'stale':
        r.prob_wall -= 3
    elif fault == 'pose':
        r.pose_wall -= 1
    elif fault == 'depth':
        r.volume = object()
        r.depth_profile = lambda path: None
    elif fault == 'changed_goal':
        r.pending_goal = (5., 1.)
        r.current_path = []
    else:
        x = 10 if fault == 'start' else 60
        r.grid[25, x] = 100  # 0.50 m, outside old 0.27 m preflight
    r.reply(4)
    r.want_since = time.monotonic() - 1
    r.tick()
    assert r.paths and not any(r.paths)
    if fault in ('start', 'goal', 'stale', 'pose'):
        assert not r.requests


def test_explicit_static_mode_still_works():
    r = Probe()
    r.args.no_live_overlay = True
    r.prob = None
    r.tick()
    assert r.paths[-1] == [r.pose, r.goal]


def test_real_time_occupancy_does_not_allow_stale_plan_or_erase_detour():
    r = Probe()
    r.grid[18:23, 30:35] = 100
    detour = [r.pose, (1.05, 4.05), (6.05, 4.05), r.goal]
    r.current_path = detour
    r.reply(4)  # new result crosses the obstacle
    assert r.paths == [detour]
    r.reply(6)
    assert r.current_path == detour
    r.grid[39:42, 30:35] = 100
    r.tick()
    assert not r.paths[-1]


def test_only_map_tf_cannot_refresh_the_vehicle_pose():
    r = Probe()
    t = NS(x=0., y=0., z=0., w=1.)
    r.tf_ob = (None, np.array([*r.pose, 0.]))
    r.pose_wall -= 1.
    tf = NS(header=NS(frame_id='stage3_map'), child_frame_id='stage3_odom',
            transform=NS(translation=t, rotation=t))
    r.on_tf(NS(transforms=[tf]))
    r.tick()
    assert r.paths == [[]]


def test_stale_slab_waits_for_new_observation():
    r = Probe('slab')
    r.slab_wall -= 4.
    r.tick()
    assert r.paths == [[]] and r.combined() is None
    r.slab_wall = time.monotonic()
    r.reply(4)
    assert r.paths[-1] == [r.pose, r.goal]
