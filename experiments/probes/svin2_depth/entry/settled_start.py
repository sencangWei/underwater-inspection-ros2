"""Dry support for the isolated B0 water-entry simulation, at 200 Hz."""
import re

SETTLE_NS = 2_000_000_000
HOLD_NS = 10_000_000_000
SAMPLES = 501


class ShoreSamples:
    """Pass one uninterrupted window to the existing C++ stationarity checks."""

    def __init__(self):
        self.first = None
        self.rows = []

    def add(self, row):
        stamp = row[0]
        if self.first is None:
            self.first = stamp
        if stamp - self.first < SETTLE_NS or len(self.rows) == SAMPLES:
            return
        if self.rows and abs(stamp - self.rows[-1][0] - 5_000_000) > 1:
            self.rows.clear()
        self.rows.append(row)

    def ready(self, camera_ns):
        return len(self.rows) == SAMPLES and self.rows[-1][0] <= camera_ns


def may_release(log, first_ns, now_ns):
    """Only use this run's actual estimator confirmation, never the simulator pose."""
    if now_ns - first_ns < HOLD_NS or not log.is_file():
        return False
    match = re.search(r'\[B0_ENTRY_DRY\] frame_ns=(\d+) samples=(\d+) warm=(\d+) bg=',
                      log.read_text(errors='replace'))
    if not match:
        return False
    stamp, samples, warm = map(int, match.groups())
    return first_ns <= stamp <= now_ns and samples >= SAMPLES and warm == SAMPLES
