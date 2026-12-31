import importlib.util
import json
import os
from pathlib import Path
import tempfile

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]


def _load_route(monkeypatch, tmp_path, path_xy):
    path = tmp_path / "path.json"
    path.write_text(json.dumps({"path_xy": path_xy}))
    base = tmp_path / "base.npz"
    np.savez(base, grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1,
             origin=np.zeros(3), frame="stage3_map")
    monkeypatch.setenv("STAGE3_LIVE_NAV_PATH", str(path))
    monkeypatch.setenv("STAGE3_LIVE_NAV_BASE_MAP", str(base))
    monkeypatch.setenv("STAGE3_LIVE_NAV_PLANNER", "nav2")
    monkeypatch.setenv("STAGE3_LIVE_NAV_REPLAN", "1")
    monkeypatch.setenv("STAGE3_LIVE_NAV_WAIT_FOR_PLAN", "1")
    spec = importlib.util.spec_from_file_location(
        "blind_goal_nav_route_test",
        ROOT / "stage3/live_opti_acoustic_nav_route.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_blind_goal_waits_for_plan_before_moving(monkeypatch, tmp_path):
    route = _load_route(monkeypatch, tmp_path, [[7.0, 0.2]])
    assert route.PLAN_STAGE == []
    assert route.NO_PATH is True
    anchor = np.array([0.0, 0.0, 2.5, 0.4])
    route.CURRENT_LOCAL = (0.1, -0.02, 0.25)
    route.LAST_LOCAL_Z = 2.1
    hold = route.reference(anchor, 0.0)
    np.testing.assert_allclose(hold, [0.1, -0.02, 2.1, 0.25])
    assert route.GOAL_STAGE == (7.0, 0.2)


def test_goal_hold_has_priority_over_empty_path_hold(monkeypatch, tmp_path):
    route = _load_route(monkeypatch, tmp_path, [[7.0, 0.2]])
    route.PLAN_STAGE = [(0.5, 0.0), (7.0, 0.2)]
    route.GOAL_HOLD_LOCAL = np.array([7.0, -0.2, 2.1, 0.2])
    route.HOLD_LOCAL = None
    route.NO_PATH = True
    route.CURRENT_STAGE = (6.9, 0.18)
    route.CURRENT_LOCAL = (6.9, -0.18, 0.3)
    anchor = np.array([0.0, 0.0, 2.5, 0.0])
    np.testing.assert_allclose(route.reference(anchor, 80.0), [7.0, -0.2, 2.1, 0.2])
    assert route.HOLD_LOCAL is None


def test_lookahead_rejoins_nearest_point_when_far_from_path(monkeypatch, tmp_path):
    route = _load_route(monkeypatch, tmp_path, [[4.0, 0.0]])
    route.PLAN_STAGE = [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)]
    route.PLAN_Z_STAGE = None
    route.NO_PATH = False
    _, target, _ = route._lookahead_target((2.0, 3.0))
    assert target == pytest.approx((2.0, 0.0))


def test_empty_nav2_path_keeps_last_geometry_while_holding(monkeypatch, tmp_path):
    route = _load_route(monkeypatch, tmp_path, [[7.0, 0.2]])
    old_plan = [(0.5, 0.0), (1.0, 0.1), (7.0, 0.2)]
    route.PLAN_STAGE = old_plan
    route.NO_PATH = False
    captured = {}

    class _Subscription:
        def create_subscription(self, _type, topic, callback, _qos):
            captured[topic] = callback
            return object()
        def report(self, *args, **kwargs):
            pass

    fake = _Subscription()
    fake.admitted = lambda: None
    route.configure(fake)

    class _Pos:
        def __init__(self, x, y, z=0.0):
            self.x, self.y, self.z = x, y, z

    class _Pose:
        def __init__(self, x, y):
            self.position = _Pos(x, y, -2.1)

    class _Point:
        def __init__(self, x, y):
            self.pose = _Pose(x, y)

    class _Msg:
        def __init__(self, pts):
            self.poses = [_Point(*p) for p in pts]

    captured['/stage3/nav/plan_path'](_Msg(old_plan))
    captured['/stage3/nav/plan_path'](_Msg([]))
    assert route.NO_PATH is True
    assert route.PLAN_STAGE == old_plan
    captured['/stage3/nav/plan_path'](_Msg(old_plan))
    assert route.NO_PATH is False
    captured['/stage3/nav/plan_path'](_Msg([(0.0, 0.0), (1.0, 0.0)]))
    assert route.NO_PATH is False
    assert route.PLAN_STAGE == [(0.0, 0.0), (1.0, 0.0)]
    around = [(0., 0.), (.5, 1.), (1., 1.), (1.5, 1.), (2., 0.)]
    captured['/stage3/nav/plan_path'](_Msg(around))
    around[1] = (.5, -1.)
    captured['/stage3/nav/plan_path'](_Msg(around))
    assert route.PLAN_STAGE == around


def test_depth_profile_segments_must_stay_in_certified_space():
    import sys
    sys.path.insert(0, str(ROOT / "stage4"))
    sys.path.insert(0, str(ROOT / "stage3"))
    from live_nav2_replanner import certify_depth_profile
    from volume_planner import CertifiedSpace, OCCUPIED, Volume

    voxels = np.zeros((40, 40, 40), dtype=np.int8)
    voxels[20, :, :] = OCCUPIED  # wall column across the middle of the volume
    cert = CertifiedSpace(Volume(voxels, [0.0, 0.0, 0.0], 0.1, "local_ned"), 0.2)
    clear = [(0.6, 2.0), (1.5, 2.0)]
    assert certify_depth_profile(cert, clear, [2.0, 2.0]) == (True, 0)
    crossing = [(0.6, 2.0), (3.4, 2.0)]
    assert certify_depth_profile(cert, crossing, [2.0, 2.0]) == (False, 1)


def test_depth_profile_uses_only_certified_transitions():
    import types
    from scipy.ndimage import distance_transform_edt
    from live_nav2_replanner import LiveNav2Replanner, certify_depth_profile
    from volume_planner import CertifiedSpace, OCCUPIED, Volume

    voxels = np.zeros((120, 50, 100), dtype=np.int8)  # 0.06 m: x 7.2, y 3.0, z 6.0
    voxels[50:58, 32:40, 30:36] = OCCUPIED           # clutter beside the z=2.1 band
    volume = Volume(voxels, [0.0, 0.0, 0.0], 0.06, "local_ned")
    cert = CertifiedSpace(volume, 0.55)
    res = volume.step
    stub = types.SimpleNamespace(
        volume=volume, cert=cert, cert_safe=cert.safe,
        cert_margin=distance_transform_edt(cert.safe, sampling=res),
        zlo=int(round(1.5 / res)), zhi=int(round(3.5 / res)),
        args=types.SimpleNamespace(preferred_depth=2.1, max_depth_slope=1.0))
    stub.zvals = volume.origin[2] + (np.arange(stub.zlo, stub.zhi) + .5) * res
    path_ned = [(1.0 + 0.08 * k, 1.5) for k in range(64)]
    zs = LiveNav2Replanner.depth_profile(stub, [(x, -y) for x, y in path_ned])
    assert zs is not None
    assert max(zs) > 2.5
    assert certify_depth_profile(cert, path_ned, zs)[0]

    # In open water prefer an interior layer over skimming the certified edge.
    stub.args.preferred_depth = 2.99
    short = [(1., -1.5), (1.1, -1.5)]
    stub.cert_safe[:, :, 50:] = False
    stub.cert_margin = distance_transform_edt(stub.cert_safe, sampling=res)
    profile = LiveNav2Replanner.depth_profile(stub, short)
    assert max(profile) <= 2.8
