from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_revisit import measured_holds, trajectory_clock
from t2_revisit_reference import TASK_SECONDS, reference, within_corridor


def test_return_has_same_heading_depth_and_first_viewpoint():
    anchor = np.array([1., 2., 2.5, .35])
    initial, mid, final = (reference(anchor, t) for t in (7., 19., TASK_SECONDS))
    np.testing.assert_allclose(initial, final)
    np.testing.assert_allclose(mid[2:], anchor[2:])
    assert np.isclose(np.linalg.norm(mid[:2] - initial[:2]), .48)
    for t in np.linspace(0., TASK_SECONDS, 101):
        assert within_corridor(anchor, reference(anchor, t))


def test_plot_reconstructs_paused_reference_time_without_advancing_in_failure():
    ns = 10**9
    times = np.array([0, 1, 2, 3, 4, 5]) * ns
    events = [dict(event='tracking_loss', source_ns=ns),
              dict(event='tracking_resumed', source_ns=3*ns),
              dict(event='tracking_loss', source_ns=4*ns)]
    elapsed, windows = trajectory_clock(times, 0, events, 5*ns)
    np.testing.assert_array_equal(elapsed, [0., 1., 1., 1., 2., 2.])
    assert windows == [(ns, 3*ns), (4*ns, 5*ns)]


def test_measured_holds_do_not_require_unadmitted_z_and_keep_missing_return():
    samples = np.array([[.3, .01, np.nan, .05], [.78, .02, np.nan, .05]])
    result = measured_holds(samples, np.array([8., 19.]), np.array([True, True]))
    assert result['entry']['xy_m'] == [.3, .01]
    assert np.isclose(result['departure_m'], .480104155)
    assert result['entry_to_return_m'] is None
