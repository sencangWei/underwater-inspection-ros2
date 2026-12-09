"""Versioned, loss-aware time metadata for the Stonefish sample-clock lane."""

from dataclasses import asdict, dataclass
from enum import Enum
from uuid import uuid4


class TimeStatus(str, Enum):
    CONVERGING = 'converging'
    VALID = 'valid'
    INVALID = 'invalid'


NATIVE_SIM_TIME = 'stonefish_native_sample'
SIM_CALIBRATION = 'stonefish16-native-sample-zero-v1'
SIM_GRID_BOUND_NS = 10_000_000


@dataclass(frozen=True)
class TimeMetadata:
    clock_map_id: str
    time_status: TimeStatus
    sample_time_raw_ns: int | None
    sample_time_session_ns: int | None
    time_source: str
    time_offset_ns: int
    time_uncertainty_ns: int | None
    calibration_id: str
    reason: str
    stream: str
    mapped_time_ns: int | None
    time_uncertainty_kind: str | None

    def as_dict(self):
        result = asdict(self)
        result['time_status'] = self.time_status.value
        return result


class TimeContract:
    """One identity map per live/recorded /clock epoch, never a receive-time fit.

    Pass only validated Stonefish source-stamped streams. No wall or hardware
    value is rewritten into simulation time by this class. Consumers must clear
    queued data on map change or pass its original ID to classify().
    """

    def __init__(self, *, session_id=None, verify_ticks=3, max_age_ns=400_000_000):
        if type(verify_ticks) is not int or verify_ticks < 2:
            raise ValueError('verify_ticks must be an integer of at least two')
        if type(max_age_ns) is not int or max_age_ns <= 0:
            raise ValueError('max_age_ns must be a positive integer')
        if session_id is not None and (not isinstance(session_id, str) or not session_id):
            raise ValueError('session_id must be a nonempty string')
        self.session_id = session_id or uuid4().hex
        self.verify_ticks = verify_ticks
        self.max_age_ns = max_age_ns
        self._epoch = -1
        self.reset()

    @property
    def clock_map_id(self):
        return f'stonefish-identity:{self.session_id}:{self._epoch}'

    def reset(self):
        """Invalidate the old map on known provider restart or clock reset."""
        self._epoch += 1
        self.clock_ns = 0
        self._ticks = 0
        self._invalid = False
        return self.clock_map_id

    @property
    def status(self):
        if self._invalid:
            return TimeStatus.INVALID
        return TimeStatus.VALID if self._ticks >= self.verify_ticks else TimeStatus.CONVERGING

    def observe_clock(self, stamp_ns):
        if type(stamp_ns) is not int or stamp_ns <= 0:
            if not self._invalid:
                self.reset()
            self._invalid = True
            return self.status
        if self._invalid or stamp_ns < self.clock_ns:
            self.reset()
        if stamp_ns > self.clock_ns:
            self.clock_ns = stamp_ns
            self._ticks += 1
        return self.status

    def classify(self, source_ns, *, stream='odometry', max_age_ns=None, clock_map_id=None,
                 native_source_verified=True):
        """Describe sample time without applying transport delay or double δt."""
        age_limit = self.max_age_ns if max_age_ns is None else max_age_ns
        if type(age_limit) is not int or age_limit <= 0:
            raise ValueError('max_age_ns must be a positive integer')
        status = self.status
        reason = 'native_source_matches_clock'
        kind = NATIVE_SIM_TIME
        mapped = None
        raw = source_ns if type(source_ns) is int else None
        if raw is None or raw <= 0 or not native_source_verified:
            status, kind, reason = TimeStatus.INVALID, 'unverified', 'unverified_sample_stamp'
        elif clock_map_id is not None and clock_map_id != self.clock_map_id:
            status, reason = TimeStatus.INVALID, 'clock_epoch_mismatch'
        elif status is TimeStatus.INVALID:
            reason = 'invalid_clock'
        elif self.clock_ns and raw > self.clock_ns:
            status, reason = TimeStatus.CONVERGING, 'waiting_for_source_clock'
        elif self.clock_ns and self.clock_ns - raw > age_limit:
            status, reason = TimeStatus.INVALID, 'stale_source_stamp'
        elif status is TimeStatus.CONVERGING:
            reason = 'building_clock_epoch'
        else:
            mapped = raw
        return TimeMetadata(
            self.clock_map_id, status, raw, mapped, kind, 0,
            SIM_GRID_BOUND_NS if mapped is not None else None,
            SIM_CALIBRATION, reason, stream, mapped,
            'conservative_simulation_tick_bound' if mapped is not None else None,
        )
