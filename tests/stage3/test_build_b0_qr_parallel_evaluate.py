from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from build_t2_full_target_qr_probe import patch_parallel_evaluate


def test_parallel_evaluate_preserves_solver_and_gates():
    # Fixture is the relevant sequence expected in the already patched QR
    # header, independent of a native build being present on the test host.
    fixture = '''#include <array>
// A is already feature-projected
  ::ceres::Problem::EvaluateOptions options;
  options.apply_loss_function = true;
  options.num_threads = 1;
  double cost = 0.;
  if (!problem.Evaluate(options,&cost,nullptr,nullptr,&jacobian)) return false;
  if (jacobian.num_cols != size + 3 * static_cast<int>(nuisance.size())) return false;
  if (!horizontal_heading_gradient &&
      mode==Stage2VelocityCovarianceMode::velocity_and_gyro_bias && fullTargetQrEnabled()) {
    if (!targetQrCovariance(reduced_jac,target,backward_rank,cov,axes)) return false;
    Eigen::Map<Eigen::Matrix<double,6,6,Eigen::RowMajor>> pose_result(p);
  }
'''
    patched = patch_parallel_evaluate(fixture)
    assert 'if (!value) return 1;' in patched
    assert 'setting=="4" ? 4 : setting=="2" ? 2 : 1;' in patched
    assert 'options.num_threads = full_qr ? fullQrEvaluateThreads() : 1;' in patched
    assert 'options.apply_loss_function = true;' in patched
    assert 'targetQrCovariance(reduced_jac,target,backward_rank,cov,axes)' in patched
    assert '!horizontal_heading_gradient &&' in patched
    with pytest.raises(ValueError, match='anchor'):
        patch_parallel_evaluate(patched)
