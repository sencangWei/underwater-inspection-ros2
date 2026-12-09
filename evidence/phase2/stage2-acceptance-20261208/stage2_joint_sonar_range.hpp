#ifndef STAGE2_JOINT_SONAR_RANGE_HPP_
#define STAGE2_JOINT_SONAR_RANGE_HPP_

#include <cmath>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ceres/sized_cost_function.h>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/ceres/PoseManifold.hpp>
#include <okvis/kinematics/Transformation.hpp>

namespace okvis {
namespace ceres {

// A range between the scan-time sonar phase centre and an existing visual
// landmark. Association happens before construction, outside the cost.
// Pose is [tx,ty,tz,qx,qy,qz,qw]. Landmark is [X,Y,Z,w] (fixed w tangent).
class Stage2JointSonarRange final : public ::ceres::SizedCostFunction<1, 7, 4>, public ErrorInterface {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Stage2JointSonarRange(const okvis::kinematics::Transformation& T_S_SoBeam, double range, double information)
      : phaseCenter_S_(T_S_SoBeam.r()), range_(range), weight_(std::sqrt(information)) {
    if (!phaseCenter_S_.allFinite() || !std::isfinite(range_) || range_ <= 0.0 ||
        !std::isfinite(weight_) || weight_ <= 0.0) {
      throw std::invalid_argument("invalid sonar range, information or phase-center transform");
    }
  }

  size_t residualDim() const override { return 1; }
  size_t parameterBlocks() const override { return 2; }
  size_t parameterBlockDim(size_t id) const override { return id == 0 ? 7 : (id == 1 ? 4 : 0); }
  std::string typeInfo() const override { return "Stage2JointSonarRange"; }

  bool Evaluate(double const* const* parameters, double* residuals, double** jacobians) const override {
    return EvaluateWithMinimalJacobians(parameters, residuals, jacobians, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* parameters, double* residuals,
                                    double** jacobians, double** jacobiansMinimal) const override {
    Eigen::Map<const Eigen::Matrix<double,7,1>> pose(parameters[0]);
    Eigen::Map<const Eigen::Vector4d> h(parameters[1]);
    if (!pose.allFinite() || !h.allFinite() || std::abs(h[3]) <= 1.0e-8) return false;
    const double qnorm = pose.tail<4>().norm();
    if (!std::isfinite(qnorm) || qnorm <= 1.0e-12) return false;
    const Eigen::Vector4d qcoef = pose.tail<4>() / qnorm;
    const Eigen::Quaterniond q(qcoef[3], qcoef[0], qcoef[1], qcoef[2]);
    const Eigen::Vector3d landmark = h.head<3>() / h[3];
    const Eigen::Vector3d offset = q * phaseCenter_S_;
    const Eigen::Vector3d delta = landmark - (pose.head<3>() + offset);
    const double expected = delta.norm();
    if (!std::isfinite(expected) || expected <= 1.0e-12) return false;

    residuals[0] = weight_ * (range_ - expected);
    if (!std::isfinite(residuals[0])) return false;
    const Eigen::Vector3d weightedDirection = (weight_ / expected) * delta;

    if ((jacobians && jacobians[0]) || (jacobiansMinimal && jacobiansMinimal[0])) {
      Eigen::Matrix<double,1,6> minimal;
      minimal.head<3>() = weightedDirection.transpose();
      // OKVIS applies the pose rotation increment on the left in world axes.
      minimal.tail<3>() = offset.cross(weightedDirection).transpose();
      if (!minimal.allFinite()) return false;
      if (jacobiansMinimal && jacobiansMinimal[0]) {
        Eigen::Map<Eigen::Matrix<double,1,6>> out(jacobiansMinimal[0]);
        out = minimal;
      }
      if (jacobians && jacobians[0]) {
        Eigen::Matrix<double,7,1> normalized = pose;
        normalized.tail<4>() = qcoef;
        Eigen::Matrix<double,6,7,Eigen::RowMajor> lift;
        PoseManifold::liftJacobian(normalized.data(), lift.data());
        Eigen::Map<Eigen::Matrix<double,1,7>> out(jacobians[0]);
        out = minimal * lift;
        // Evaluate() uses the normalized-quaternion extension off the manifold.
        out.tail<4>() /= qnorm;
        if (!out.allFinite()) return false;
      }
    }

    if ((jacobians && jacobians[1]) || (jacobiansMinimal && jacobiansMinimal[1])) {
      const Eigen::RowVector3d xyz = -weightedDirection.transpose() / h[3];
      if (!xyz.allFinite()) return false;
      if (jacobiansMinimal && jacobiansMinimal[1]) {
        // The native HomogeneousPointManifold Plus changes XYZ and holds w fixed.
        Eigen::Map<Eigen::RowVector3d> out(jacobiansMinimal[1]);
        out = xyz;
      }
      if (jacobians && jacobians[1]) {
        Eigen::Map<Eigen::RowVector4d> out(jacobians[1]);
        out.head<3>() = xyz;
        out[3] = -xyz.dot(landmark);
        if (!out.allFinite()) return false;
      }
    }
    return true;
  }

 private:
  const Eigen::Vector3d phaseCenter_S_;
  const double range_;
  const double weight_;
};

}  // namespace ceres
}  // namespace okvis

#endif  // STAGE2_JOINT_SONAR_RANGE_HPP_
