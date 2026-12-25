from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
import live_opti_acoustic_entry_dither as route
import live_opti_acoustic_two_face_revisit as base


def test_xyz_reference_and_corridor_identical_for_full_prefix():
    assert route.TASK_SECONDS == 49.
    assert route.within_corridor is base.within_corridor
    ticks = np.linspace(0., route.TASK_SECONDS, 1961)
    for anchor in (np.array([-5.15, 0., 2.5, 0.]),
                   np.array([4., -2., 2.5, .41])):
        original = np.array([base.reference(anchor, t) for t in ticks])
        dithered = np.array([route.reference(anchor, t) for t in ticks])
        assert original[:,:3].tobytes() == dithered[:,:3].tobytes()
        assert all(route.within_corridor(anchor, pose) for pose in dithered)
        outside = (ticks <= route.DITHER_START_S) | (ticks >= route.DITHER_END_S)
        assert original[outside].tobytes() == dithered[outside].tobytes()


def test_yaw_full_amplitude_period_and_rate():
    ticks = np.linspace(8.,32.,24001)
    yaws = np.rad2deg([route.yaw_dither(t) for t in ticks])
    assert yaws.min() == pytest.approx(-10.)
    assert yaws.max() == pytest.approx(10.)
    core = np.linspace(10.,25.,301)
    assert [route.yaw_dither(t) for t in core] == pytest.approx(
        [route.yaw_dither(t+5.) for t in core], abs=1.e-14)
    assert np.max(np.abs(np.diff(yaws))/np.diff(ticks)) <= 2.*np.pi*10./5.+1.e-9
    anchor = np.array([-5.15, 0., 2.5, 0.])
    prefix = np.linspace(0., route.TASK_SECONDS, 4901)
    reference_deg = np.rad2deg([route.reference(anchor, t)[3] for t in prefix])
    assert np.max(np.abs(np.diff(reference_deg))/np.diff(prefix)) < 16.


@pytest.mark.parametrize('boundary', [8., 10., 30., 32.])
def test_yaw_dither_is_c1_at_each_taper_boundary(boundary):
    h = 1.e-6
    before, at, after = [route.yaw_dither(t) for t in (boundary-h, boundary, boundary+h)]
    assert abs(before-at) < 1.e-6
    assert abs(after-at) < 1.e-6
    assert (at-before)/h == pytest.approx((after-at)/h, abs=1.e-7)
