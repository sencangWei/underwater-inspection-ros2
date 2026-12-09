#include "AcousticTiltRows.hpp"

#include <cassert>
#include <iostream>

int main() {
  using okvis::ceres::AcousticTiltRows;
  using okvis::ceres::PoseError;
  using okvis::kinematics::Transformation;

  constexpr double sigma = 0.08726646259971647;
  PoseError::information_t information = PoseError::information_t::Identity() * 1e8;
  information(3, 3) = information(4, 4) = 1.0 / (sigma * sigma);
  const Eigen::Quaterniond reference(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()));
  const auto startup = std::make_shared<PoseError>(Transformation(Eigen::Vector3d::Zero(), reference), information);
  const AcousticTiltRows rows(startup);
  assert(rows.residualDim() == 2 && rows.parameterBlocks() == 1 && rows.parameterBlockDim(0) == 7);

  const auto probe = [&](const Eigen::Quaterniond& q, bool zeroTilt) {
    const double pose[] = {2., 3., 4., q.x(), q.y(), q.z(), q.w()};
    const double* params[] = {pose};
    double residual[2], original[6], tiltJac[14], originalJac[42], originalMinimal[36], localOnly[12];
    double* jac[] = {tiltJac};
    double* baseJac[] = {originalJac};
    double* baseMin[] = {originalMinimal};
    double* min[] = {localOnly};
    assert(startup->EvaluateWithMinimalJacobians(params, original, baseJac, baseMin));
    assert(rows.Evaluate(params, residual, jac));
    for (size_t i = 0; i < 2; ++i) {
      assert(residual[i] == original[i+3]);
      if (zeroTilt) assert(std::abs(residual[i]) < 1e-14);
    }
    for (size_t i = 0; i < 14; ++i) assert(tiltJac[i] == originalJac[3*7+i]);
    assert(rows.EvaluateWithMinimalJacobians(params, residual, nullptr, min));
    for (size_t i = 0; i < 12; ++i) assert(localOnly[i] == originalMinimal[3*6+i]);
  };

  const Eigen::Quaterniond yaw(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond pitch(Eigen::AngleAxisd(-0.23, Eigen::Vector3d::UnitY()));
  probe(yaw*reference, true);
  probe(yaw*pitch*reference, false);
  std::cout << "Tilt-only residuals and both Jacobian forms equal original rows 3/4. "
               "No translation or pure world yaw residual retained.\n";
}
