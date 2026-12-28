import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_manual as manual


class FakeNode:
    def __init__(self):
        self.tick = 0
        self.pressure = (0, 2.1, 0.0)
        self.loss = False
        self.reports = []

    def admitted(self):
        return (np.array([0.0, 0.0, 2.1, 0.0, 0.0, 0.0]),
                np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), 0)

    def report(self, event, **data):
        self.reports.append(event)


def _fresh(monkeypatch, tmp_path):
    monkeypatch.setattr(manual, 'BUS', tmp_path)
    monkeypatch.setattr(manual, '_node', None)
    monkeypatch.setattr(manual, '_nav', None)
    monkeypatch.delenv('STAGE3_LIVE_NAV_REPLAN', raising=False)
    node = FakeNode()
    manual.configure(node)
    return node


def test_manual_reference_tracks_command_and_writes_state(monkeypatch, tmp_path):
    node = _fresh(monkeypatch, tmp_path)
    anchor = np.array([0.0, 0.0, 2.5, 0.0])
    (tmp_path / 'command').write_text(json.dumps([time.monotonic(), 1, 0, 0, 0]))
    first = manual.reference(anchor, 0.0)
    assert abs(first[0]) < 1e-6 and abs(first[1]) < 1e-6
    assert 2.1 <= first[2] <= 2.5  # target ramps toward the measured depth
    node.tick = 100_000_000
    second = manual.reference(anchor, 0.1)
    assert second[0] > 0.005
    state = json.loads((tmp_path / 'state').read_text())
    assert state['axes'] == [1, 0, 0, 0]
    assert state['auto'] is False


def test_manual_reference_ignores_stale_command(monkeypatch, tmp_path):
    node = _fresh(monkeypatch, tmp_path)
    anchor = np.array([0.0, 0.0, 2.5, 0.0])
    (tmp_path / 'command').write_text(json.dumps([time.monotonic() - 2.0, 1, 0, 0, 0]))
    out = manual.reference(anchor, 0.0)
    state = json.loads((tmp_path / 'state').read_text())
    assert state['axes'] == [0, 0, 0, 0]
    assert abs(out[0]) < 1e-6


def test_manual_handover_to_auto_route(monkeypatch, tmp_path):
    node = _fresh(monkeypatch, tmp_path)
    sentinel = np.array([9.0, 8.0, 7.0, 6.0])
    manual._nav = SimpleNamespace(reference=lambda anchor, elapsed: sentinel, NO_PATH=False,
                                  GOAL_HOLD_LOCAL=None, PLAN_Z_STAGE=[-2.1, -2.1])
    (tmp_path / 'auto').write_text('')
    out = manual.reference(np.array([0.0, 0.0, 2.5, 0.0]), 1.0)
    assert out is sentinel
    assert 'manual_auto_handover' in node.reports


def test_manual_target_is_bounded_around_anchor(monkeypatch, tmp_path):
    node = _fresh(monkeypatch, tmp_path)
    anchor = np.array([0.0, 0.0, 2.5, 0.0])
    (tmp_path / 'command').write_text(json.dumps([time.monotonic(), 1, 0, 0, 0]))
    for k in range(1, 60):
        node.tick = k * 100_000_000
        out = manual.reference(anchor, k * 0.1)
    assert out[0] <= anchor[0] + manual.HI[0] + 1e-9
    assert manual.within_corridor(anchor, [0.0, 0.0, 2.5, 0.0])
    assert not manual.within_corridor(anchor, [30.0, 0.0, 2.5, 0.0])


def test_web_goal_waits_for_matching_certified_path(monkeypatch, tmp_path):
    _fresh(monkeypatch, tmp_path)
    anchor = np.array([0., 0., 2.5, 0.])
    follow = np.array([.1, .25, 2.13, 1.])
    nav = SimpleNamespace(reference=lambda a, e: follow, NO_PATH=False, GOAL_HOLD_LOCAL=None,
                          PLAN_STAGE=[(0., 0.), (6.99, .21)], PLAN_Z_STAGE=[-2.13, -2.13])
    manual._nav = nav
    (tmp_path / 'goal').write_text('[4, -2.5]')
    (tmp_path / 'auto').write_text('{}')
    hold = manual.reference(anchor, 0.)
    np.testing.assert_allclose(hold, [0., 0., 2.1, 0.])
    nav.PLAN_STAGE[-1] = (3.99, -2.49)
    nav.PLAN_Z_STAGE = None
    np.testing.assert_allclose(manual.reference(anchor, 1.), hold)
    nav.PLAN_Z_STAGE = [-2.13, -2.13]
    assert manual.reference(anchor, 2.) is follow
    (tmp_path / 'goal').write_text('[1.2, 0]')
    np.testing.assert_allclose(manual.reference(anchor, 3.), hold)
    nav.PLAN_STAGE[-1] = (1.23, .03)
    assert manual.reference(anchor, 4.) is follow
    nav.NO_PATH = True
    np.testing.assert_allclose(manual.reference(anchor, 5.), hold)
    nav.NO_PATH = False
    assert manual.reference(anchor, 6.) is follow


def test_auto_lookahead_does_not_accumulate_xy_integral(monkeypatch, tmp_path):
    node = FakeNode()
    integral = np.array([2., 1., 0., .25])
    node.position = SimpleNamespace(
        integral=integral,
        compute_control=lambda *args: (np.r_[integral[:2], np.zeros(4)], {}))
    monkeypatch.setattr(manual, 'BUS', tmp_path)
    monkeypatch.setattr(manual, '_node', None)
    monkeypatch.setattr(manual, '_nav', None)
    monkeypatch.delenv('STAGE3_LIVE_NAV_REPLAN', raising=False)
    manual.configure(node)
    monkeypatch.setattr(manual, '_auto', True)
    tau, _ = node.position.compute_control(np.zeros(4), np.zeros(6), np.zeros(6), .01)
    np.testing.assert_allclose(tau[:2], [0., 0.])
    assert integral[3] == .25
