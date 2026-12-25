"""Exercise the opt-in pilot wrapper without spinning ROS or commanding motion."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from pilot_epoch_interlock import guard_pilot


class PilotStub:
    def __init__(self):
        self.args = SimpleNamespace(feedback_source='svin2')
        self.tick, self.exit_code = 8, None
        self.anchor, self.qualified_since = [2., .5, 2.5, 1.], 3
        self.odom, self.health, self.recovery_stamps = {4: 1}, {4: 1}, {4}
        self.pause_source_ns, self.z_integral = 6, .5
        self.actions = []
        self.position = SimpleNamespace(reset=lambda: self.actions.append(('controller_reset',)))

    def send(self, *axes):
        self.actions.append(('send', axes or (0., 0., 0., 0.)))

    def report(self, event, **data):
        self.actions.append((event, data))

    def step(self):
        self.actions.append(('base_step', self.anchor))

    def on_status(self, message):
        self.actions.append(('base_status', json.loads(message.data)))


def message(epoch, *, source='svin2', valid=True):
    return SimpleNamespace(data=json.dumps(dict(feedback_source=source, clock_map_id=epoch,
                                                 horizontal_valid=valid)))


def test_same_epoch_loss_recovery_and_unrelated_input_keep_base_policy():
    pilot = guard_pilot(PilotStub)()
    pilot.on_status(message(None))
    assert pilot.feedback_epoch is None and not pilot.actions
    pilot.on_status(message('test:0'))
    pilot.on_status(message('test:0', valid=False))
    pilot.on_status(message('unrelated:1', source='truth'))
    pilot.on_status(message('test:0'))
    pilot.step()
    assert [row[0] for row in pilot.actions] == ['base_status']*3+['base_step']
    assert pilot.feedback_epoch == 'test:0'
    assert pilot.anchor == [2., .5, 2.5, 1.]
    assert not pilot.local_epoch_halted


def test_estimator_reset_clears_anchor_halts_at_zero_and_rejects_recovery_frames():
    pilot = guard_pilot(PilotStub)()
    pilot.on_status(message('test:0'))
    pilot.on_status(message('test:1', valid=False))
    pilot.on_status(message('test:1'))
    pilot.step()
    assert pilot.local_epoch_halted and pilot.exit_code == 2
    assert pilot.anchor is None and pilot.qualified_since is None
    assert not pilot.odom and not pilot.health and not pilot.recovery_stamps
    assert pilot.pause_source_ns is None and pilot.z_integral == 0.
    assert [row[0] for row in pilot.actions] == ['base_status', 'controller_reset', 'send', 'run_failed', 'send']
    assert pilot.actions[-1] == ('send', (0., 0., 0., 0.))
    assert pilot.actions[-2][1] == dict(reason='local_estimator_epoch_changed', previous_clock_map_id='test:0',
                                        new_clock_map_id='test:1', previous_anchor_cleared=True,
                                        requires_fresh_operator_task=True)


def test_new_pilot_can_establish_the_new_epoch_without_inheriting_old_state():
    Pilot = guard_pilot(PilotStub)
    old = Pilot()
    old.on_status(message('test:0'))
    old.on_status(message('test:1'))
    fresh = Pilot()
    fresh.anchor = None
    fresh.on_status(message('test:1'))
    assert old.local_epoch_halted and fresh.anchor is None
    assert fresh.feedback_epoch == 'test:1' and not fresh.local_epoch_halted
    assert [action[0] for action in fresh.actions] == ['base_status']
