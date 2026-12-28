"""No world geometry is passed to the planner, including in the U-trap test."""
import numpy as np
import pytest

from b0.mapping.volume import CertifiedSpace, Volume
from b0.navigation.unknown_goal import UnknownGoal


def volume(grid):
    return Volume(grid, (0., 0., 0.), .2, 'local_ned')


def test_no_launch_on_unknown_or_isolated_rays():
    grid = np.full((40, 30, 20), -1, dtype='i1')
    planner = UnknownGoal((6., 2.))
    for _ in range(2):
        status, path = planner.plan(volume(grid), (2., 2., 2.))
        assert status == 'start_uncertified' and not path
        grid[:, 10, 10] = 0


def test_no_frontier_in_fully_observed_sealed_chamber():
    grid = np.zeros((40, 30, 20), dtype='i1')
    grid[19] = 1
    status, path = UnknownGoal((6., 2.)).plan(volume(grid), (2., 2., 2.))
    assert status == 'no_reachable_frontier' and not path


def test_vertical_detour_when_only_passage_is_over_barrier():
    grid = np.zeros((45, 25, 28), dtype='i1')
    grid[20, :, 13:] = 1
    start = (2.1, 2.1, 3.1)
    planner = UnknownGoal((6.1, 2.1))
    status, path = planner.plan(volume(grid), start)
    assert status == 'goal' and path[-1][:2] == planner.goal
    assert min(p[2] for p in path) < 2.
    cert = CertifiedSpace(volume(grid), .55)
    assert all(cert.edge_free(a, b) for a, b in zip(path, path[1:]))
    grid[20] = 1
    assert not planner.plan(volume(grid), start)[1]


def test_u_trap_reveals_only_local_cells_and_requires_retreat():
    world = np.zeros((65, 55, 14), dtype='i1')
    world[13:35, [19, 35], :] = 1
    world[34, 19:36, :] = 1
    observed = np.full_like(world, -1)
    start = (5.1, 5.5, 1.5)
    planner = UnknownGoal((10.1, 5.5))
    track = [start]
    # Ideal local voxel observations. The wall extends past the sensing
    # window on both sides at the dead end. Never send the hidden map.
    for _ in range(90):
        x, y, _ = volume(observed).index(track[-1])
        window = np.s_[max(0,x-11):x+12, max(0,y-11):y+12, :]
        observed[window] = world[window]
        v = volume(observed)
        status, path = planner.plan(v, track[-1])
        assert path, (status, track[-1])
        cert = CertifiedSpace(v, .55)
        assert path[0] == track[-1]
        assert all(cert.edge_free(a, b) for a, b in zip(path, path[1:]))
        if status == 'goal':
            track.extend(path[1:])
            break
        track.append(path[1])
    assert track[-1][:2] == planner.goal
    assert min(p[0] for p in track) < 2.


def test_reject_negative_tracking_margin():
    with pytest.raises(ValueError):
        UnknownGoal((1, 0), tracking_margin=-.1)


def test_step_gate_odom_frame_depth_freshness_and_empty_plan(monkeypatch):
    import importlib
    import time
    from types import SimpleNamespace
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    import live_unknown_goal
    route = importlib.reload(live_unknown_goal)
    monkeypatch.setenv('STAGE3_UNKNOWN_GOAL', '2 1')
    pose = np.array([0., 0., 2., 0., 0., 0.])
    anchor = pose[[0, 1, 2, 5]]
    controls = SimpleNamespace(integral=np.ones(3),
                               compute_control=lambda *args: (np.ones(6), {}))
    subs = {}
    node = SimpleNamespace(
        tick=2_000_000_000, pressure=(2_000_000_000, 2., time.monotonic()),
        admitted=lambda: (pose, np.zeros(6), node.tick), loss=False, position=controls,
        create_subscription=lambda cls, name, cb, qos: subs.update(path=cb),
        report=lambda *a, **kw: None)
    route.configure(node)
    assert np.array_equal(route.reference(anchor, 0.), anchor)
    assert np.array_equal(controls.compute_control(None, pose, None, .01)[0][:2], [0., 0.])
    node.fls_safety_active = True
    assert np.array_equal(controls.compute_control(None, pose, None, .01)[0][:2], [1., 1.])
    node.fls_safety_active = False
    msg = Path()
    msg.header.stamp.sec = 2
    for x, y in [(0., 0.), (2., 1.)]:
        point = PoseStamped()
        point.pose.position.x = x
        point.pose.position.y = y
        point.pose.position.z = -2.
        msg.poses.append(point)
    msg.header.frame_id = 'stage3_map'
    subs['path'](msg)
    assert np.array_equal(route.reference(anchor, .2), anchor)
    msg.header.frame_id = 'stage3_odom'
    subs['path'](msg)
    out = route.reference(anchor, .3)
    assert out[0] > 0 and out[1] < 0 and out[2] == 2.
    assert np.linalg.norm(out[:2]) == pytest.approx(.1)
    node.tick += 1_500_000_001
    node.pressure = (node.tick, 2., time.monotonic())
    assert np.array_equal(route.reference(anchor, .5), anchor)
    assert route._last_reason == 'stale_map'
    msg.header.stamp.sec = 3
    pose[0] = .3
    subs['path'](msg)
    route.reference(anchor, .6)
    assert route._last_reason == 'outside_step'
    msg.poses = []
    subs['path'](msg)
    route.reference(anchor, .7)
    assert route._last_reason == 'no_certificate'
    assert route.GOAL_HOLD_LOCAL is None


def test_observation_to_pilot_closed_loop_and_retarget(monkeypatch, tmp_path):
    """Real message callbacks, ideal pose following and local sensor data only."""
    import importlib
    import time
    from types import SimpleNamespace
    import live_unknown_goal
    from live_probability_map import ProbabilityMapNode

    route = importlib.reload(live_unknown_goal)
    monkeypatch.setenv('STAGE3_UNKNOWN_GOAL', '1.2 0.5')
    click = [(1.2, -.5)]
    monkeypatch.setattr(route, 'requested_goal', lambda current: click[0])
    pose = np.array([0., 0., 2.5, 0., 0., 0.])
    anchor = pose[[0, 1, 2, 5]]
    subs = {}
    pilot = SimpleNamespace(
        tick=2_000_000_000, position=SimpleNamespace(compute_control=None),
        admitted=lambda: (pose, np.zeros(6), pilot.tick), loss=False,
        create_subscription=lambda cls, name, cb, qos: subs.update(path=cb),
        report=lambda *args, **kw: None)
    route.configure(pilot)
    mapper = SimpleNamespace(
        explorer=UnknownGoal(click[0], tracking_margin=.10),
        explore_pub=SimpleNamespace(publish=subs['path']), dump=tmp_path/'map.npz')

    def update(free, missing=None):
        pilot.tick += 300_000_000
        pilot.pressure = (pilot.tick, pose[2], time.monotonic())
        mapper.stereo_stamp = pilot.tick - 100_000_000
        mapper.sonar_stats = {}
        mapper.sonar_stamps = {s: 0 if s == missing else mapper.stereo_stamp
                               for s in ('echo', 'port', 'starboard')}
        odom = pose[:3] * [1, -1, -1]
        mapper.last_body = (pilot.tick, odom, None)
        grid = dict(resolution=.1, origin=odom-2.55,
                    state=np.full((51, 51, 51), 0 if free else -1, dtype='i1'))
        ProbabilityMapNode.publish_unknown_goal(mapper, grid)
        return route.reference(anchor, 0.)

    for sensor in ('echo', 'port', 'starboard'):
        assert np.allclose(update(True, missing=sensor), anchor)
    assert np.allclose(update(False), anchor)
    for _ in range(22):
        target = update(True)
        assert np.linalg.norm(target[:3] - pose[:3]) <= .100001
        pose[:3] = target[:3]
        if route.GOAL_HOLD_LOCAL is not None:
            break
    assert np.allclose(route.GOAL_HOLD_LOCAL[:3], [1.2, -.5, 2.5])
    # New goal is outside the fully observed local crop. Its outer rim
    # must still provide a reachable viewpoint.
    click[0] = (-1., 0.)
    assert np.allclose(route.reference(anchor, 0.)[:3], pose[:3])
    assert route.GOAL_HOLD_LOCAL is None and route._path is None
    assert update(True)[0] < pose[0]
    assert np.allclose(update(False)[:3], pose[:3])
    assert route._last_reason == 'no_certificate'


def test_launch_counts_include_exterior_and_match_certificate():
    grid = np.zeros((21,21,21), dtype='i1')
    v = Volume(grid, (0.,0.,0.), .1, 'local_ned')
    planner = UnknownGoal((1., 1.), tracking_margin=.10)
    p = v.center((10,10,10))
    v.voxels[2,10,10] = -1
    v.voxels[10,18,10] = 1
    v.voxels[19,10,10] = 1  # beyond the inflated clearance
    assert planner.plan(v, p) == ('start_uncertified', [])
    assert planner.coverage['occupied'] == planner.coverage['unknown'] == 1
    v.voxels[2,10,10] = v.voxels[10,18,10] = 0
    assert planner.plan(v, p)[0] == 'goal'
    assert planner.coverage['free'] == planner.coverage['total']
    assert planner.plan(v, v.center((0,0,0)))[0] == 'start_uncertified'
    assert planner.coverage['unknown'] > 0
