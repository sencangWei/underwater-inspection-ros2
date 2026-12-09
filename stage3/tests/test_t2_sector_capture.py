from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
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


def test_longest_gap_counts_start_and_end_even_with_no_accepted_pair():
    seconds = 10**9
    assert biggest_gap([], 3*seconds, 10*seconds) == 7
    assert biggest_gap([4*seconds,6*seconds], 3*seconds, 10*seconds) == 4
