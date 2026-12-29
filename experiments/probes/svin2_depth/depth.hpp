#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <optional>
#include <okvis/ceres/PoseError.hpp>

namespace b0depth {

// B0 supported stationary launch, 10 Hz pressure. Discard two extremes
// at either end. Refuse an unstable launch instead of re-zeroing later.
inline std::optional<double> reference(std::array<double,11> depths) {
  for (double d : depths) if (!std::isfinite(d)) return {};
  std::sort(depths.begin(), depths.end());
  if (depths[9] - depths[1] > 0.012) return {};
  return std::accumulate(depths.begin()+2, depths.end()-2, 0.0) / 7;
}

// Only for the diagonal world-frame gauge, never for a sensor covariance.
// The inverse is a pseudoinverse on constrained axes. Z stays free after
// pressure is admitted, even across intervals with no measurements.
class Gauge final : public okvis::ceres::PoseError {
 public:
  Gauge(const okvis::kinematics::Transformation& pose, const information_t& info) {
    measurement_ = pose;
    information_ = info;
    squareRootInformation_ = info.diagonal().cwiseSqrt().asDiagonal();
    covariance_.setZero();
    for (int k = 0; k < 6; ++k) {
      if (info(k,k) > 0) covariance_(k,k) = 1.0 / info(k,k);
    }
    pressure = info(2,2) == 0;
  }
  bool pressure;
};

// One factor per camera interval with the existing information. Evaluate
// interpolated world Z at the mean measurement time, without future data.
class DepthAtTime final : public ::ceres::SizedCostFunction<1,7,7>,
                          public okvis::ceres::ErrorInterface {
 public:
  DepthAtTime(double alpha, double down, double information)
      : alpha_(alpha), down_(down), weight_(std::sqrt(information)) {}

  size_t residualDim() const override { return 1; }
  size_t parameterBlocks() const override { return 2; }
  size_t parameterBlockDim(size_t i) const override { return i < 2 ? 7 : 0; }
  std::string typeInfo() const override { return "DepthAtTime"; }

  bool Evaluate(double const* const* p, double* r, double** j) const override {
    return EvaluateWithMinimalJacobians(p, r, j, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* p, double* r,
                                    double** j, double** jm) const override {
    if (!(alpha_ >= 0 && alpha_ <= 1)) return false;
    r[0] = weight_ * ((1-alpha_)*p[0][2] + alpha_*p[1][2] + down_);
    for (int i = 0; i < 2; ++i) {
      const double dz = weight_ * (i ? alpha_ : 1-alpha_);
      if (j && j[i]) {
        std::fill_n(j[i], 7, 0.);
        j[i][2] = dz;
      }
      if (jm && jm[i]) {
        std::fill_n(jm[i], 6, 0.);
        jm[i][2] = dz;
      }
    }
    return std::isfinite(r[0]);
  }

 private:
  double alpha_, down_, weight_;
};

}  // namespace b0depth
