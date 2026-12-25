from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_acoustic_submap_replay import as_cloud, normal_ratio, persistent_submap, previous_packet


def test_only_causal_nonoverlapping_past_packet_is_selected():
    row = dict(support_first_ns=100,reference_ns=120)
    old = dict(support_last_ns=75,decision_clock_ns=88)
    recent = dict(support_last_ns=95,decision_clock_ns=116)
    shared = dict(support_last_ns=100,decision_clock_ns=118)
    late = dict(support_last_ns=97,decision_clock_ns=121)
    assert previous_packet([recent,late,old,shared],row) == recent
    assert previous_packet([shared,late],row) is None


def test_persistence_removes_isolated_returns_without_inventing_wall_rank():
    points = np.array([[0.,0.],[0.,.1],[0.,.2]])
    norm = np.tile([1.,0.],(3,1))
    noisy = as_cloud(np.vstack([points,[2.,-.5]]),np.vstack([norm,[0.,1.]]))
    later = as_cloud(points + [.02,0.],norm)
    xy, normals = persistent_submap(noisy,later,.18)
    assert len(xy) == 6
    assert normal_ratio(normals) == 0.


def test_two_orthogonal_face_directions_keep_a_lateral_constraint():
    assert normal_ratio(np.tile(np.eye(2),(3,1))) == 1.
