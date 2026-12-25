from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from score_t2_sector_capture import biggest_gap, sector_phases


def beam(tick, bearing):
    return dict(stamp_ns=tick, bearing_bin=bearing)


def test_staged_capture_keeps_only_measured_same_sector_epochs():
    rows = [beam(1, -32), beam(2, 16), beam(3, 15), beam(4, -63), beam(5, 1),
            beam(6, 0), beam(7, -84), beam(8, -20)]
    changes = [dict(requested_source_ns=3, ack_source_ns=3, sector=[-63,1]),
               dict(requested_source_ns=6, ack_source_ns=6, sector=[-84,-20])]
    result = sector_phases(rows,(-32,16),changes)
    assert result == [((-32,16), rows[:2]), ((-63,1), rows[3:5]), ((-84,-20), rows[6:])]


def test_staged_capture_refuses_unobserved_change_or_sector_excursion():
    change = [dict(requested_source_ns=2, ack_source_ns=2, sector=[-63,1])]
    with pytest.raises(ValueError, match='starting bearing'):
        sector_phases([beam(1,-32),beam(2,1)],(-32,16),change)
    with pytest.raises(ValueError, match='match captured'):
        sector_phases([beam(1,-32),beam(2,-63),beam(3,2)],(-32,16),change)


def test_measured_new_edge_can_precede_service_observer_tick_by_one_physics_tick():
    ns = 10**9
    old = beam(ns-20_000_000, -12)
    transition = beam(ns-10_000_000, -63)
    subsequent = beam(ns+20_000_000, -62)
    changes = [dict(requested_source_ns=ns,ack_source_ns=ns,sector=[-63,1])]
    assert sector_phases([old,transition,subsequent],(-32,16),changes) == [
        ((-32,16),[old]), ((-63,1),[transition,subsequent])]


def test_float_roundoff_preserves_measured_switch_edge_without_adding_a_tick():
    # Actual 4090D T2 capture: first native low-edge pulse was 10 ms + 2 ns
    # before the requested service tick at this absolute source epoch.
    requested = 33_090_128_738_186_002
    old = beam(requested-40_000_002, -2)
    transition = beam(requested-10_000_002, -63)
    next_beam = beam(requested+9_999_998, -62)
    later_turnaround = beam(requested+2_659_999_998, -63)
    change = [dict(requested_source_ns=requested, ack_source_ns=requested, sector=[-63,1])]
    assert sector_phases([old,transition,next_beam,later_turnaround],(-44,16),change) == [
        ((-44,16),[old]), ((-63,1),[transition,next_beam,later_turnaround])]
    with pytest.raises(ValueError, match='starting bearing'):
        sector_phases([old,beam(requested-10_000_005,-63),next_beam],(-44,16),change)


def test_longest_gap_counts_start_and_end_even_with_no_accepted_pair():
    seconds = 10**9
    assert biggest_gap([], 3*seconds, 10*seconds) == 7
    assert biggest_gap([4*seconds,6*seconds], 3*seconds, 10*seconds) == 4
