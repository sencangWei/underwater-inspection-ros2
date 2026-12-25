from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_acoustic_inertial_shadow import parse_pair
from t2_causal_xy import CausalXY, NS
from t2_delayed_map_xy import (ContinuousMapXY, DelayedDisplacement, DelayedMapXY,
                               HISTORY_NS, OUTPUT_CORRECTION_MAX_MPS)


START = 10 * NS
STEP = 20_000_000


def test_delayed_factor_updates_current_map_but_does_not_rewrite_previous_output():
    local, mapping = CausalXY(START), DelayedMapXY(START)
    ref, mov, ready = [START + i*STEP for i in (10, 20, 40)]
    p = parse_pair(f'{ref} {mov} {ready} {ref} {mov} .15 0')
    for engine in (local, mapping):
        engine.feed_pair(p)
    kept = []
    for i in range(41):
        tick = START+i*STEP
        for engine in (local, mapping):
            engine.feed_attitude(tick, (0, 0, 0, 1))
        a = local.feed_imu(tick, (0, 0, 0), (0, 0, 0))
        b = mapping.feed_imu(tick, (0, 0, 0), (0, 0, 0))
        if i < 40:
            kept.append(b)
            assert np.array_equal(a.position, b.position)
    assert np.allclose(a.position, (0, 0))
    assert b.position[0] > 0 and b.position[1] == 0
    assert np.array_equal(kept[-1].position, (0, 0))
    assert local.updates == mapping.updates == 1
    assert not b.recent_acoustic


def test_history_has_a_preboundary_bracket_but_does_not_store_whole_mission():
    mapper = DelayedDisplacement(START)
    for i in range(501):
        mapper.advance(START+i*STEP)
    assert mapper.ticks[1] >= mapper.last-HISTORY_NS
    assert mapper.ticks[0] < mapper.last-HISTORY_NS
    assert len(mapper.ticks) <= HISTORY_NS//STEP+2
    reference = mapper.last-HISTORY_NS+STEP//2
    moving = mapper.last-NS-STEP//2
    mapper.observe(reference,moving,[.2,-.15])
    assert mapper.mean[0,0] > 0
    assert mapper.mean[0,1] < 0
    assert np.allclose(mapper.cov, mapper.cov.T)
    assert np.linalg.eigvalsh(mapper.cov)[0] > -1e-10
    with pytest.raises(ValueError, match='outside'):
        mapper.observe(START,moving,[.2,0])


def test_extra_transport_delay_does_not_shift_source_anchors_or_final_posterior():
    def run(delay):
        engine = DelayedMapXY(START)
        for ref, mov, ready in ((10, 20, 25), (30, 44, 48)):
            a,b,c = [START+i*STEP for i in (ref,mov,ready+delay)]
            engine.feed_pair(parse_pair(f'{a} {b} {c} {a} {b} .1 .05'))
        values = []
        for i in range(85):
            tick = START+i*STEP
            engine.feed_attitude(tick, (0, 0, 0, 1))
            values.append(engine.feed_imu(tick, (0, 0, 0), (0, 0, 0)).position)
        return values

    immediate, delayed = run(0), run(10)
    assert not np.allclose(immediate[25], delayed[25])
    assert np.allclose(immediate[-1], delayed[-1], atol=1e-12)


def test_continuous_output_reconciles_only_after_arrival_without_changing_posterior():
    reports = [[], []]
    engines = [typ(START, lambda e, buf=log, **fields: buf.append((e, fields)))
               for typ, log in zip((DelayedMapXY, ContinuousMapXY), reports)]
    ref, mov, ready = [START+i*STEP for i in (10, 20, 40)]
    factor = parse_pair(f'{ref} {mov} {ready} {ref} {mov} 1.25 -.2')
    for engine in engines:
        engine.feed_pair(factor)
    states = []
    for i in range(251):
        tick = START+i*STEP
        for engine in engines:
            engine.feed_attitude(tick, (0, 0, 0, 1))
        a, b = [eng.feed_imu(tick, (0, 0, 0), (0, 0, 0)) for eng in engines]
        assert b.acoustic_age == a.acoustic_age and b.recent_acoustic == a.recent_acoustic
        assert np.array_equal(engines[0].map_filter.mean, engines[1].map_filter.mean)
        if i <= 40:
            assert np.allclose(b.position, (0, 0))
        if i > 40:
            before, previous = states[-1]
            paid = (b.position-previous.position) - (a.position-before.position)
            assert np.linalg.norm(paid) <= OUTPUT_CORRECTION_MAX_MPS*STEP/NS + 1e-12
            assert np.allclose(b.velocity, (b.position-previous.position)*NS/STEP)
        states.append((a,b))
    assert np.linalg.norm(states[40][0].position) > .1
    assert np.linalg.norm(states[-1][0].position-states[-1][1].position) < +        np.linalg.norm(states[40][0].position)
    assert reports[0] == reports[1]
    assert np.array_equal(states[40][1].position, np.zeros(2))
