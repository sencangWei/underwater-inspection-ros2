import json

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

import live_opti_acoustic_manual as pilot
from manual_hold import anchor, displacement
from stereo_rig import Mount


def test_release_point_in_body_and_blank_water():
    rng = np.random.default_rng(42)
    k = np.array([[400., 0., 320.], [0., 400., 180.], [0., 0., 1.]])
    left, right, now = [np.zeros((360, 640), np.uint8) for _ in range(3)]
    for x in range(50, 620, 40):
        for y in range(40, 340, 40):
            patch = rng.integers(0, 255, (10, 10), dtype=np.uint8)
            d = rng.integers(6, 13)
            for img, u in [(left, x), (right, x-d), (now, x+d)]:
                img[y:y+10, u:u+10] = patch
    mount = Mount((.3, -.06, 0), Rotation.from_euler('xyz', [np.pi/2, 0, np.pi/2]))
    ref = anchor(left, right, k, .12)
    np.testing.assert_allclose(displacement(ref, now, k, mount)[:2], [0, .12], atol=.015)
    np.testing.assert_allclose(displacement(ref, left, k, mount)[:2], 0, atol=.003)
    assert anchor(left*0, right*0, k, .12) is None


def test_no_unconfirmed_or_continuous_push(tmp_path):
    def tick(ms, x, progress=None, release=1, age=0):
        now = ms*10**6
        (tmp_path/'hold_delta').write_text(json.dumps([release, now-age, x, 0, 24]))
        return pilot.manual_correction(tmp_path, 1, now, [0, 0], progress)
    for result in [tick(350, .35, age=250000001), tick(350, .35, release=2),
                   tick(350, .35, age=-1), tick(350, .001)]:
        assert result[0] == (0., 0.)
    tau, progress, _ = tick(500, -.3)
    assert tau == (-8., 0.)
    assert progress == (500_000_000, .3)
    assert tick(5100, -.25, progress)[2] == 'correcting'
    tau, progress, status = tick(5100, -.301, progress)
    assert status == 'stopped' and tau == (0., 0.)
    assert tick(6100, -.25, progress)[0] == (0., 0.)


def test_release_brakes_only_with_recent_observation(tmp_path):
    now = 300_000_000
    check = pilot.manual_correction
    assert check(tmp_path, 1, now, [.3, 0], None)[0] == (0., 0.)
    (tmp_path/'hold_delta').write_text(json.dumps([1, now, .03, 0, 24]))
    assert check(tmp_path, 1, now, [.3, 0], None)[0] == (-8., 0.)
    (tmp_path/'hold_delta').write_text(json.dumps([1, now*4, .03, 0, 24]))
    assert check(tmp_path, 1, now*4, [.3, 0], None)[0] == (0., 0.)


def test_pose_drift_cannot_drive_hold_or_override_guard(tmp_path, monkeypatch):
    from types import SimpleNamespace

    guard = np.array([-12., 4., 3., 0., 0., 1.])
    position = SimpleNamespace(integral=np.zeros(6),
                               compute_control=lambda *args: (guard.copy(), {}))
    node = SimpleNamespace(position=position, tick=5_000_000_000)
    monkeypatch.setattr(pilot, '_node', None)
    monkeypatch.setattr(pilot, 'BUS', tmp_path)
    monkeypatch.delenv('STAGE3_LIVE_NAV_REPLAN', raising=False)
    pilot.configure(node)
    monkeypatch.setattr(pilot, '_axes', [0]*4)
    monkeypatch.setattr(pilot, '_hold_since', 1)
    monkeypatch.setattr(pilot, '_progress', None)
    (tmp_path/'hold_delta').write_text(json.dumps([1, node.tick, .002, -.003, 45]))
    pose = np.array([-.4, .01, 2., 0., 0., 0.])

    def compute():
        return position.compute_control(np.zeros(4), pose, np.zeros(6), .02)[0]

    np.testing.assert_allclose(compute(), [0., 0., 3., 0., 0., 0.])
    pilot._axes = [1, 0, 0, 0]
    assert compute()[0] > 0
    node.fls_safety_active = True
    np.testing.assert_allclose(compute(), guard)


def test_reject_single_frame_spike_at_end_of_quad03():
    from manual_hold import corroborated

    before = (.018, .030, 22)
    spike = (-.037, .123, 18)
    after = (.021, .032, 21)
    assert not corroborated((1, before), 200_000_001, spike)
    assert corroborated((200_000_001, spike), 430_000_001, after)
    assert not corroborated(None, 1, spike)
    assert not corroborated((1, spike), 1, spike)
    assert not corroborated((1, spike), 250_000_002, spike)
    assert not corroborated((1, spike), 200_000_001, (.13, 0., 40))
    assert corroborated((1, spike), 200_000_001, (-.04, .14, 27))


def test_watchdog_baseline_after_outward_motion_and_hard_timeout(tmp_path):
    def observe(ms, vx, progress):
        now = ms * 1_000_000
        (tmp_path/'hold_delta').write_text(json.dumps([0, now, .18, 0, 42]))
        return pilot.manual_correction(tmp_path, 0, now, [vx, 0], progress)
    _, p, _ = observe(3000, -.02, None)
    assert p is None
    _, p, _ = observe(3600, .01, p)
    assert p == (3_600_000_000, .18)
    assert observe(5600, -.02, p)[2] == 'stopped'
    _, forced, _ = observe(5000, -.02, None)
    assert observe(7000, -.02, forced)[2] == 'stopped'


def test_sparse_release_retries_same_stamp_without_relaxing_gates(monkeypatch):
    import manual_hold as h

    rng = np.random.default_rng(87)
    k = np.array([[400., 0., 320.], [0., 400., 180.], [0., 0., 1.]])
    left = rng.integers(0, 255, (360, 640), dtype=np.uint8)
    right = np.roll(left, -10, axis=1)
    mount = Mount((0., 0., 0.), Rotation.identity())
    ref = anchor(left, right, k, .12)
    original = h.track

    def sparse(a, b, points, window=21):
        assert a is left
        if window == 21:
            return points, np.zeros(len(points), bool)
        return original(a, b, points, window)

    trace = []
    np.testing.assert_allclose(displacement(ref, left, k, mount, trace)[:2], 0, atol=.003)
    assert len(trace) == 1
    monkeypatch.setattr(h, 'track', sparse)
    trace = []
    np.testing.assert_allclose(displacement(ref, left, k, mount, trace)[:2], 0, atol=.003)
    assert len(trace) == 2
    assert displacement(ref, np.zeros_like(left), k, mount) is None
