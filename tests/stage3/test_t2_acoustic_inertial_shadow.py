from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from t2_acoustic_inertial_shadow import NS, attitude_samples, continuous_shadow, parse_pair


def test_causal_attitude_never_uses_anchor_that_arrives_late():
    t = np.arange(8, dtype=np.int64) * 20_000_000
    q = attitude_samples(t, NS + t, np.zeros((len(t), 3)),
                         t[[1, 3]], NS + t[[3, 5]],
                         Rotation.from_rotvec([[0, 0, 0], [0, 0, 1.]]).as_quat())
    assert list(q) == [3, 4, 5, 6, 7]
    assert np.allclose(q[4][0].as_rotvec(), [0, 0, 0])
    assert np.allclose(q[5][0].as_rotvec(), [0, 0, 1.])


def test_delayed_frd_pair_does_not_jump_or_rewrite_shadow_position():
    start = 10 * NS
    t = start + np.arange(400) * 20_000_000
    p1 = parse_pair("10200000000 11200000000 11500000000 10100000000 11400000000 0 .2")
    p2 = parse_pair("12200000000 13200000000 13500000000 12100000000 13400000000 0 .2")
    pairs = [(p.available, p, Rotation.identity()) for p in (p1, p2)]
    pos, base, status, used = continuous_shadow(start, t, np.zeros((len(t), 2)), pairs)
    assert len(used) == 2
    assert np.all(base == 0.)
    assert np.all(pos[t <= p1.available] == 0.)
    assert np.all(status[t < p2.available] == "unknown")
    assert np.all(pos[t > p1.available, 1] < 0.)  # body right is negative y in world Z-up
    assert np.max(np.abs(np.diff(pos[:, 1]))) < .02
    assert status[-1] == "unknown"  # lack of observation never means healthy


def test_joins_cannot_cross_unknown_imu_history():
    with pytest.raises(ValueError, match="gap"):
        continuous_shadow(NS, np.array([NS, NS + 20_000_000, NS + 80_000_000]),
                          np.zeros((3, 2)), [])
