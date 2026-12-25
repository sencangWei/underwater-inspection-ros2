from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from score_b0_visual_loop import align_se3, pair_delta, trajectory_metrics


def test_loop_scoring_discloses_gauge_difference_and_uses_no_scale():
    points = np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
    rot = Rotation.from_euler('xy',[-.4,.7])
    reference = rot.apply(points) + [1.,2.,3.]
    np.testing.assert_allclose(align_se3(points,reference),reference,atol=1e-12)
    assert np.linalg.norm(align_se3(points*2,reference)-reference)>.1
    shifted = points + [.08,0.,0.]
    metric = trajectory_metrics(points,shifted,reference,(points[0], Rotation.identity(),reference[0],rot))
    assert metric['unoptimized']['first_raw_pose_gauge_rmse_m']<1e-12
    np.testing.assert_allclose(metric['optimized']['first_raw_pose_gauge_rmse_m'],.08)
    assert metric['optimized']['independent_se3_rms_m']<1e-12


def test_return_metrics_measure_relative_error_in_observer_coordinates():
    r=Rotation.from_euler('z',.5)
    a=np.column_stack((r.as_matrix(),[1.,0.,0.]))
    b=np.column_stack((r.as_matrix(),[1.,2.,0.]))
    result=pair_delta(a,b,(Rotation.identity(),np.zeros(3)),(Rotation.identity(),r.inv().apply([0.,2.,0.])))
    np.testing.assert_allclose(result['relative_position_error_m'],0.)
    np.testing.assert_allclose(result['position_change_m'],2.)
