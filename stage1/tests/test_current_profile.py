import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from current_profile import update_period, velocity_at
from render_case import load_case


def test_factor_controls_are_exact_pairs():
    currents = {case: load_case(case)["current"] for case in ("T2", "S1", "D1", "T5")}
    assert all(update_period(cfg) == 0.1 for cfg in currents.values())
    observed_speed, observed_headings = [], []
    for i in range(271):
        t = i / 10
        vectors = {case: velocity_at(cfg, t) for case, cfg in currents.items()}
        n, e, d = vectors["T5"]
        speed = math.hypot(n, e)
        bearing = math.atan2(e, n)
        assert 0.15 <= speed <= 0.45 and d == 0
        assert vectors["T2"] == (0.0, 0.3, 0.0)
        assert vectors["S1"] == pytest.approx((0, speed, 0))
        assert vectors["D1"] == pytest.approx((0.3 * n / speed, 0.3 * e / speed, 0))
        observed_speed.append(speed)
        observed_headings.append(n)
        assert velocity_at(currents["T5"], t) == vectors["T5"]
    assert max(observed_speed) - min(observed_speed) > 0.10
    assert min(observed_headings) < -0.1 < 0.1 < max(observed_headings)


@pytest.mark.parametrize("knot", [5.5, 7.5, 11, 15, 16.5, 22.5])
def test_flow_changes_smoothly_at_each_knot(knot):
    current = load_case("T5")["current"]
    a, b, c = (velocity_at(current, knot + delta) for delta in (-1e-5, 0, 1e-5))
    assert math.dist(a, c) < 1e-5
    assert tuple(y - x for x, y in zip(a, b)) == pytest.approx(tuple(z - y for y, z in zip(b, c)), abs=1e-10)


def test_existing_profiles_and_seed_change():
    assert velocity_at(load_case("B0")["current"], 2) == (0.0, 0.0, 0.0)
    assert velocity_at(load_case("T3")["current"], 2) == pytest.approx((0.0, 0.45, 0.0))
    current = load_case("T5")["current"]
    assert velocity_at(current, 0) == pytest.approx((0, 0.3, 0))
    assert velocity_at(current, 15) != velocity_at(dict(current, seed=current["seed"] + 1), 15)
