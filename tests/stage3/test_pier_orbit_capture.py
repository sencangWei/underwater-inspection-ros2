"""The paired pier trial inherits the existing two inspection arcs."""
import numpy as np

from sonar_sweep_reference import AREA_CURVE, AREA_WINDOWS, GUARDED_END, QUICK_LAPS, QUICK_PERIOD


def test_capture_stops_at_last_main_pier_lap():
    finish = GUARDED_END['pier']
    assert finish == AREA_WINDOWS[0][1] < AREA_WINDOWS[1][0]
    assert finish == QUICK_LAPS['main']['low'] + QUICK_PERIOD
    for begin in QUICK_LAPS['main'].values():
        yaw = AREA_CURVE([begin, begin+QUICK_PERIOD])[:, 3]
        assert np.isclose(yaw[0]-yaw[1], 2*np.pi)
