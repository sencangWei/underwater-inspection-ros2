from pathlib import Path
import math
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from horizontal_authority_gate import (
    ARM_NS, FRESH_NS, MAX_XY_N, NS, STATE_MAX_NS, WALL_MAX_NS, XY_SLEW_NPS, ZERO,
    HorizontalAuthorityGate,
)

RAW = (10.0, -10.0, 2.0, 0.4, -0.3, 1.1)
FRAME = "bluerov2/base_link"
T0 = NS * 50


def health(stamp, *, anchor=None, status="acoustic_recent", valid=False):
    anchor = stamp if anchor is None else anchor
    return dict(source_ns=stamp, last_moving_ns=anchor, acoustic_age_ns=stamp-anchor,
                status=status, horizontal_control_valid=valid)


def feed(gate, stamp, *, sample=None, frame=FRAME, command=RAW):
    gate.on_clock(stamp, stamp)
    if sample is not None:
        gate.on_health(sample, stamp)
    if command is not None:
        gate.on_command(stamp, command, frame, stamp)
    return gate.step(stamp)


def test_no_health_and_no_opt_in_fail_closed_on_xy_only():
    g = HorizontalAuthorityGate()
    first = feed(g, T0)
    assert first.reason == "no_health"
    assert first.axes == (0, 0, *RAW[2:])
    sample = feed(g, T0+NS//10, sample=health(T0+NS//10))
    assert sample.reason == "health_not_control_valid"
    assert sample.axes == first.axes
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    h = health(T0)
    del h["horizontal_control_valid"]
    assert feed(g, T0, sample=h).reason == "health_not_control_valid"


def test_loss_immediate_preserves_other_axes_and_recovery_rearms_from_zero():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    step = NS//10
    elapsed = 0
    for i in range(31):
        elapsed = i*step
        t = T0+elapsed
        last = feed(g, t, sample=health(t))
        assert last.axes[2:] == RAW[2:]
        if elapsed <= ARM_NS:
            assert last.axes[:2] == (0, 0)
    assert last.state == "enabled"
    assert math.hypot(*last.axes[:2]) == pytest.approx(MAX_XY_N)
    t = T0 + elapsed + step
    fell = feed(g, t, sample=health(t, status="inertial_degraded"))
    assert fell.state == "blocked"
    assert fell.reason == "acoustic_degraded"
    assert fell.axes == (0, 0, *RAW[2:])

    previous = fell.axes
    for i in range(29):
        elapsed = (i+1)*step
        stamp = t+elapsed
        request = RAW if i <= 13 else (-RAW[0], -RAW[1], *RAW[2:])
        recovery = feed(g, stamp, sample=health(stamp), command=request)
        assert recovery.axes[2:] == RAW[2:]
        assert math.dist(previous[:2], recovery.axes[:2]) <= XY_SLEW_NPS*step/NS+1e-9
        assert math.hypot(*recovery.axes[:2]) <= MAX_XY_N+1e-9
        if elapsed-step <= ARM_NS:
            assert recovery.axes[:2] == (0, 0)
        previous = recovery.axes
    assert recovery.axes[0] < 0


def test_anchor_age_recomputed_even_when_health_tick_is_fresh():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    sample = health(T0, anchor=T0-FRESH_NS)
    assert feed(g, T0, sample=sample).state == "arming"
    delayed = feed(g, T0+1)
    assert delayed.reason == "acoustic_stale"
    assert delayed.axes == (0, 0, *RAW[2:])


def test_old_health_and_repeated_stamps_cannot_extend_authority():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    sample = health(T0)
    feed(g, T0, sample=sample)
    for i in range(1, 8):
        t = T0+i*NS//10
        state = feed(g, t, sample=sample)
        if t > T0+STATE_MAX_NS:
            assert state.reason == "health_stale"
        assert state.axes[:2] == (0, 0)


def test_stale_command_and_stalled_or_regressed_clock_neutralize_all_axes():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    assert feed(g, T0, sample=health(T0)).axes[2:] == RAW[2:]
    t = T0+NS//2
    assert feed(g, t, sample=health(t), command=None).reason == "command_stale"
    stalled = g.step(t+WALL_MAX_NS+1)
    assert stalled.reason == "clock_stale"
    assert stalled.axes == ZERO
    g.on_clock(T0, t+WALL_MAX_NS+2)
    t += WALL_MAX_NS+3
    assert feed(g, t, sample=health(t)).reason == "clock_regressed"
    assert g.step(t).axes == ZERO


def test_wrench_or_health_which_overtakes_clock_waits_for_its_source_tick():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    assert feed(g, T0, sample=health(T0)).state == "arming"
    future = T0+NS//100
    # Different DDS topics can arrive out of order for the same source tick.
    g.on_health(health(future), T0)
    g.on_command(future, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0), FRAME, T0)
    early = g.step(T0)
    assert early.command.source_ns == T0
    assert early.axes[2:] == RAW[2:]
    g.on_clock(future, T0)
    arrived = g.step(T0)
    assert arrived.command.source_ns == future
    assert arrived.axes == (0.0, 0.0, 3.0, 4.0, 5.0, 6.0)
    g.on_command(0, ZERO, "", T0)
    assert g.step(T0).axes == ZERO


def test_malformed_health_never_opens_xy():
    g = HorizontalAuthorityGate(allow_diagnostic=True)
    sample = health(T0)
    sample["acoustic_age_ns"] = 11
    trial = feed(g, T0, sample=sample)
    assert trial.reason == "invalid_acoustic_stamp"
    assert trial.axes == (0, 0, *RAW[2:])
    g.on_health(None, T0)
    assert g.step(T0).reason == "no_health"
