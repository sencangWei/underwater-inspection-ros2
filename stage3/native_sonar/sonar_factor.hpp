#pragma once
#include <Eigen/Geometry>
#include <ceres/sized_cost_function.h>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/ceres/PoseManifold.hpp>
#include <cmath>
#include <string>

namespace b0sonar {

inline void endpointJacobian(int i, const Eigen::Vector3d& t, const Eigen::Quaterniond& q,
                             const Eigen::Vector3d& world_arm, const Eigen::Vector3d& w,
                             double** j, double** jm) {
  Eigen::Matrix<double, 1, 6> m;
  m << w.transpose(), world_arm.cross(w).transpose();
  if (jm && jm[i]) {
    Eigen::Map<Eigen::Matrix<double, 1, 6>> dest(jm[i]);
    dest = m;
  }
  if (j && j[i]) {
    Eigen::Matrix<double, 6, 7, Eigen::RowMajor> lift;
    Eigen::Matrix<double, 7, 1> pose;
    pose << t, q.normalized().coeffs();
    okvis::ceres::PoseManifold::liftJacobian(pose.data(), lift.data());
    Eigen::Map<Eigen::Matrix<double, 1, 7>> dest(j[i]);
    dest = m * lift;
    dest.tail<4>() /= q.norm();
  }
}

// B0 only. Unary point-to-plane residual for a sonar endpoint against a
// locally accumulated static sonar map. The map plane (normal, centroid) is
// fixed at association time; only the current pose parameter is optimized.
class MapPlaneError final : public ::ceres::SizedCostFunction<1, 7>,
                            public okvis::ceres::ErrorInterface {
 public:
  MapPlaneError(const Eigen::Vector3d& body_point, const Eigen::Vector3d& normal,
                const Eigen::Vector3d& centroid, double sqrt_information)
      : body_point_(body_point), normal_(normal), centroid_(centroid),
        sqrt_information_(sqrt_information) {}

  size_t residualDim() const override { return 1; }
  size_t parameterBlocks() const override { return 1; }
  size_t parameterBlockDim(size_t i) const override { return i == 0 ? 7 : 0; }
  std::string typeInfo() const override { return "B0SonarPlane"; }

  bool Evaluate(double const* const* p, double* r, double** j) const override {
    return EvaluateWithMinimalJacobians(p, r, j, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* p, double* r,
                                    double** j, double** jm) const override {
    const Eigen::Map<const Eigen::Vector3d> t(p[0]);
    const Eigen::Map<const Eigen::Quaterniond> q(p[0] + 3);
    if (!t.allFinite() || !(q.norm() > 1.e-9)) return false;
    const Eigen::Quaterniond qn = q.normalized();
    const Eigen::Vector3d world_arm = qn * body_point_;
    const Eigen::Vector3d diff = t + world_arm - centroid_;
    r[0] = sqrt_information_ * normal_.dot(diff);
    if (!std::isfinite(r[0])) return false;
    if ((j && j[0]) || (jm && jm[0])) {
      endpointJacobian(0, t, q, world_arm, normal_ * sqrt_information_, j, jm);
    }
    return true;
  }

 private:
  Eigen::Vector3d body_point_;
  Eigen::Vector3d normal_;
  Eigen::Vector3d centroid_;
  double sqrt_information_;
};

}  // namespace b0sonar
