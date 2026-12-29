#pragma once

#include <ceres/sized_cost_function.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <vector>

namespace b0 {

// OKVIS declares zero derivatives below 20 cm along the camera axis,
// including points behind the camera. Keep precisely those residuals
// constant during one solve. Matching and landmark quality use the original
// observation. Re-test the seed at the start of every solve.
class ProjectionCost final : public ::ceres::SizedCostFunction<2,7,4,7> {
 public:
  ProjectionCost(std::shared_ptr<::ceres::CostFunction> original, const std::vector<double*>& blocks)
      : original_(std::move(original)), seed_{{blocks.at(0), blocks.at(1), blocks.at(2)}} {}

  // Called on the optimizer thread before Ceres dispatches workers.
  bool freezeIfDegenerate() const {
    const double w = seed_[1][3];
    if (std::abs(w) <= 1.e-8) return false;
    Eigen::Map<const Eigen::Vector3d> tws(seed_[0]), point(seed_[1]), tsc(seed_[2]);
    Eigen::Map<const Eigen::Quaterniond> qws(seed_[0] + 3), qsc(seed_[2] + 3);
    const Eigen::Vector3d body = qws.conjugate() * (point - w * tws);
    const double z = (qsc.conjugate() * (body - w * tsc)).z();
    if (z / w >= .2) return false;
    if (std::abs(z) < 1.e-12) {
      value_ = {0., 0.};
    } else if (!original_->Evaluate(seed_.data(), value_.data(), nullptr)) {
      return false;
    }
    frozen_ = true;
    return true;
  }

  void release() const { frozen_ = false; }

  bool Evaluate(double const* const* p, double* r, double** j) const override {
    if (!frozen_) return original_->Evaluate(p, r, j);
    std::copy(value_.begin(), value_.end(), r);
    if (j) {
      for (int k = 0; k < 3; ++k)
        if (j[k]) std::fill_n(j[k], 2 * parameter_block_sizes()[k], 0.);
    }
    return true;
  }

 private:
  std::shared_ptr<::ceres::CostFunction> original_;
  const std::array<const double*, 3> seed_;
  mutable bool frozen_ = false;
  mutable std::array<double, 2> value_{};
};
}  // namespace b0
