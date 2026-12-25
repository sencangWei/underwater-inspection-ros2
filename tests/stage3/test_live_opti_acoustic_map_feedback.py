from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from live_opti_acoustic_map_feedback import configure


class _FakeNode:
    def __init__(self):
        self.subscriptions = []
        self.pose = np.array([1.0, 2.0, 0.5, 0.0, 0.0, 0.1])
        self.velocity = np.array([0.2, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.admitted = self._raw

    def _raw(self):
        return self.pose.copy(), self.velocity.copy(), 123

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((topic, callback))


def _tf_message(parent, child, x, y, yaw=0.0):
    transform = SimpleNamespace(
        header=SimpleNamespace(frame_id=parent),
        child_frame_id=child,
        transform=SimpleNamespace(
            translation=SimpleNamespace(x=x, y=y, z=0.0),
            rotation=SimpleNamespace(x=0.0, y=0.0, z=float(np.sin(yaw / 2.0)),
                                     w=float(np.cos(yaw / 2.0))),
        ),
    )
    return SimpleNamespace(transforms=[transform])


def test_map_feedback_applies_canonical_stage3_map_correction_and_gates(monkeypatch):
    monkeypatch.delenv('STAGE3_MAP_FEEDBACK_TRACE', raising=False)
    node = _FakeNode()
    configure(node)
    assert len(node.subscriptions) == 1
    topic, callback = node.subscriptions[0]
    assert topic == '/stage3/live_tf'

    callback(_tf_message('stage3_map', 'stage3_odom', 0.3, 0.0))
    pose, velocity, tick = node.admitted()
    assert pose[0] == pytest.approx(1.3)
    assert pose[1] == pytest.approx(2.0)
    assert pose[5] == pytest.approx(0.1)
    assert velocity[0] == pytest.approx(0.2)
    assert tick == 123

    callback(_tf_message('stage3_map', 'stage3_odom', 1.1, 0.0))
    pose, _, _ = node.admitted()
    assert pose[0] == pytest.approx(1.0)
    assert pose[1] == pytest.approx(2.0)

    callback(_tf_message('stage3_map', 'stage3_odom', 0.0, 0.0, yaw=0.5))
    pose, _, _ = node.admitted()
    assert pose[5] == pytest.approx(0.1)


def test_map_feedback_ignores_noncanonical_frame_pair(monkeypatch):
    monkeypatch.delenv('STAGE3_MAP_FEEDBACK_TRACE', raising=False)
    node = _FakeNode()
    configure(node)
    _, callback = node.subscriptions[0]
    callback(_tf_message('stage3_echo_map', 'stage3_odom', 0.25, 0.0))
    pose, _, _ = node.admitted()
    assert pose[0] == pytest.approx(1.0)
    assert pose[1] == pytest.approx(2.0)
