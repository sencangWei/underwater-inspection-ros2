import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from time_contract import SIM_GRID_BOUND_NS, TimeContract, TimeStatus


@pytest.fixture
def clock():
    return TimeContract(session_id='fixture')


def verify(clock, first=1_000_000_000):
    for i in range(3):
        clock.observe_clock(first + 10_000_000 * i)
    return clock.clock_ns


def test_initialization_requires_distinct_clock_samples_and_never_restamps(clock):
    assert clock.classify(990_000_000).time_status is TimeStatus.CONVERGING
    for tick in (1_000_000_000,) * 9:
        assert clock.observe_clock(tick) is TimeStatus.CONVERGING
    top = verify(clock)
    meta = clock.classify(top - 15_000_000, stream='left_image')
    assert meta.time_status is TimeStatus.VALID
    packet = json.loads(json.dumps(meta.as_dict()))
    assert packet['sample_time_raw_ns'] == packet['mapped_time_ns'] == packet['sample_time_session_ns']
    assert packet['sample_time_raw_ns'] != top
    assert packet['time_offset_ns'] == 0
    assert packet['time_uncertainty_ns'] == SIM_GRID_BOUND_NS


def test_clock_regression_invalidates_prior_metadata(clock):
    top = verify(clock)
    before = clock.classify(top)
    assert clock.observe_clock(10_000_000) is TimeStatus.CONVERGING
    assert clock.clock_map_id != before.clock_map_id
    assert clock.classify(top, clock_map_id=before.clock_map_id).reason == 'clock_epoch_mismatch'
    verify(clock, 10_000_000)
    assert clock.status == 'valid'
    assert before.time_status == 'valid'


def test_bad_clock_and_external_restart_fail_closed(clock):
    before = clock.clock_map_id
    assert clock.observe_clock(0) is TimeStatus.INVALID
    assert clock.classify(1).reason == 'invalid_clock'
    invalid_epoch = clock.clock_map_id
    assert invalid_epoch != before
    assert clock.observe_clock(0) is TimeStatus.INVALID
    assert clock.clock_map_id == invalid_epoch
    verify(clock)
    new_epoch = clock.reset()
    assert new_epoch != invalid_epoch
    assert clock.status is TimeStatus.CONVERGING
    assert clock.clock_ns == 0


def test_node_recreation_uses_new_mapping_version():
    assert TimeContract().clock_map_id != TimeContract().clock_map_id


def test_stale_future_missing_and_unverified_samples_are_never_valid(clock):
    top = verify(clock)
    for sample, kwargs, status, reason in (
        (None, {}, TimeStatus.INVALID, 'unverified_sample_stamp'),
        (True, {}, TimeStatus.INVALID, 'unverified_sample_stamp'),
        (top - 400_000_001, {}, TimeStatus.INVALID, 'stale_source_stamp'),
        (top + 1, {}, TimeStatus.CONVERGING, 'waiting_for_source_clock'),
        (top - 40_000_001, {'max_age_ns': 40_000_000}, TimeStatus.INVALID, 'stale_source_stamp'),
        (top, {'native_source_verified': False}, TimeStatus.INVALID, 'unverified_sample_stamp'),
    ):
        meta = clock.classify(sample, **kwargs)
        assert (meta.time_status, meta.reason) == (status, reason)
        assert meta.sample_time_session_ns is None
        assert meta.time_uncertainty_ns is None
