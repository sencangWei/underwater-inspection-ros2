"""Opt-in local-frame interlock for the isolated Stage 3 survey pilot.

An estimator epoch change cancels the survey. A new survey must qualify and
latch its own anchor, instead of migrating an old target into a new frame.
"""

import json


def guard_pilot(base):
    """Wrap the archived pilot without changing normal same-epoch recovery."""

    class LocalEpochPilot(base):
        def __init__(self, *args, **kwargs):
            self.feedback_epoch = None
            self.local_epoch_halted = False
            super().__init__(*args, **kwargs)

        def step(self):
            if self.local_epoch_halted:
                if self.tick:
                    self.send()
                return
            return super().step()

        def on_status(self, message):
            if self.local_epoch_halted:
                return
            try:
                status = json.loads(message.data)
            except (TypeError, ValueError):
                return
            if not isinstance(status, dict) or status.get('feedback_source') != self.args.feedback_source:
                return
            epoch = status.get('clock_map_id')
            if not isinstance(epoch, str) or not epoch:
                return
            old = self.feedback_epoch
            self.feedback_epoch = epoch
            if old is None or old == epoch:
                return super().on_status(message)

            self.local_epoch_halted = True
            self.exit_code = 2
            self.anchor = None
            self.qualified_since = None
            self.odom.clear()
            self.health.clear()
            self.recovery_stamps.clear()
            self.pause_source_ns = None
            self.z_integral = 0.
            self.position.reset()
            if self.tick:
                self.send()
            self.report('run_failed', reason='local_estimator_epoch_changed',
                        previous_clock_map_id=old, new_clock_map_id=epoch,
                        previous_anchor_cleared=True, requires_fresh_operator_task=True)

    return LocalEpochPilot
