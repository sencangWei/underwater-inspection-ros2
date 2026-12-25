from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_sonar_approach_shadow import Standoff


def beam(ms, angle, distance=1.9, status='accepted_candidate_only'):
    return dict(stamp_ns=int(ms*1e6), bearing_bin=angle, range_m=distance, status=status)


def test_shadow_triggers_on_three_adjacent_echoes_and_stays_latched_when_near_echo_is_lost():
    gate = Standoff(2.)
    assert gate.step(beam(0, 0)) == 'near_candidate'
    assert gate.step(beam(29, 1)) == 'near_candidate'
    assert gate.step(beam(59, 2)) == 'would_veto_approach'
    assert gate.step(beam(89, 3, None)) == 'latched'
    assert gate.step(beam(119, 4, 7.9)) == 'latched'
    assert gate.trigger.stamp_ns == 59_000_000


@pytest.mark.parametrize('veto_break', [beam(58, 20), beam(58, 2, None),
                                       beam(58, 2, 1.9, 'peak_cluster_clipped'),
                                       beam(58, 2, 2.05), beam(58, 1), beam(91, 2)])
def test_near_echo_report_requires_observed_consecutive_front_coverage(veto_break):
    gate = Standoff(2.)
    gate.step(beam(0, 0))
    gate.step(beam(29, 1))
    assert gate.step(veto_break) != 'would_veto_approach'
    assert gate.trigger is None


def test_nonmonotonic_source_stamp_is_rejected():
    gate = Standoff()
    gate.step(beam(5, 0))
    with pytest.raises(ValueError, match='ordering'):
        gate.step(beam(5, 1))


def test_opt_in_measured_sector_catches_port_pillar_without_affecting_default():
    default, full = Standoff(), Standoff(bearing_bounds=(-32, 16))
    sequence = [beam(29*i, -25+i) for i in range(3)]
    assert all(default.step(b) == 'unknown' for b in sequence)
    assert [full.step(b) for b in sequence][-1] == 'would_veto_approach'
