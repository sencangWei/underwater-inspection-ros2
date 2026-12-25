from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_t2_replay_ned import native_pos_and_yaw_to_ned_like, score


def test_asymmetric_east_and_down_need_a_proper_native_parent_rotation():
    native_q = [Rotation.from_euler("xyz",[180.,0.,-55.],degrees=True).as_quat()]
    # FRD forward heading is +55° in NED despite native -55° yaw.
    pos, yaw = native_pos_and_yaw_to_ned_like([[1.,-3.,-.8]], native_q)
    assert np.allclose(pos, [[1.,3.,.8]])
    assert np.allclose(np.degrees(yaw), [55.])


def test_known_varying_heading_and_asymmetric_east_need_only_one_fixed_alignment():
    t = np.arange(5,dtype=np.int64)*10_000_000+1_000_000_000
    truth = np.array([[0.,0.],[.1,.2],[.3,.8],[.4,1.4],[.6,2.]])
    yaw = np.array([.10,.2,.4,.6,.82])
    use = np.array([1,2,3])
    inverse_yaw_offset = Rotation.from_euler("z",-.63)
    flip = Rotation.from_euler("x",np.pi)
    world_from_truth = flip*inverse_yaw_offset
    native_p = world_from_truth.apply(np.c_[truth[use],np.zeros(3)])+[2.,1.5,-.4]
    native_q = (world_from_truth*Rotation.from_euler("z",yaw[use])).as_quat()
    out = score(t,truth,yaw,t[use],native_p,native_q,t[1],t[2])
    assert out["full_task_rms_m"]<1e-12
    assert abs(out["median_yaw_error_deg"])<1e-10
