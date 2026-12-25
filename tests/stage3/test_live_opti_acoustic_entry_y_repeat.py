from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_entry_corner_transfer as route

ANCHOR = np.array([-5.15, 0., 2.5, route.SEED_YAW])


def test_repeat_keeps_xyz_and_existing_x_scan():
    for t in np.linspace(0., route.TASK_SECONDS, 981):
        old = route.reference_y_mid(ANCHOR, t)
        new = route.reference_y_repeat(ANCHOR, t)
        np.testing.assert_array_equal(new[:3], old[:3])
        assert route.within_corridor(ANCHOR, new)
        if any(a <= t <= b for k, (a, b) in route.PASSES.items() if k.startswith('x_')):
            np.testing.assert_array_equal(new, old)


def test_y_sweeps_are_complete_bounded_and_continuous():
    for key in ('y_reference', 'y_query'):
        a, b = route.PASSES[key]
        center = route.reference_y_mid(ANCHOR, a)[3]
        knots = np.linspace(a,b,4)
        get = lambda t: route.reference_y_repeat(ANCHOR,t)[3]
        np.testing.assert_allclose(
            np.rad2deg([get(t)-center for t in knots]), [-2.,2.,-2.,2.], atol=1e-10)
        for lo,hi in zip(knots,knots[1:]):
            grid = np.linspace(lo,hi,120)
            delta = np.diff([get(t) for t in grid])
            assert np.all(delta*np.sign(get(hi)-get(lo)) > 0.)
            assert max(np.rad2deg(abs(delta)/np.diff(grid))) <= 1.5*np.pi
        for t in knots:
            assert abs(get(t+1e-5)-get(t-1e-5)) < 1e-8
