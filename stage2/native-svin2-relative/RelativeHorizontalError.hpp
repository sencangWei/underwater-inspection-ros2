#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <ceres/autodiff_cost_function.h>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/ceres/PoseManifold.hpp>

namespace okvis {
namespace ceres {

// Connects four distinct, time-bracketing T_WB pose blocks in this order:
// reference lower/upper, then moving lower/upper. The two observations are
// forward and right translation of the IMU/body origin, in the leveled
// reference body. OKVIS world Z is up, and body and IMU origins coincide.
// No attitude or vertical measurement is added. The reference orientation
// is used only to express the predicted translation in observed axes.
class RelativeHorizontalError final : public ::ceres::SizedCostFunction<2, 7, 7, 7, 7>,
                                      public ErrorInterface {
 public:
  RelativeHorizontalError(double u, double v, double x, double y, double inv_sigma)
      : autodiff_(new Prediction{u, v, x, y, inv_sigma}) {
    if (!(u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0) || !std::isfinite(x) ||
        !std::isfinite(y) || !std::isfinite(inv_sigma) || !(inv_sigma > 0.0)) {
      throw std::invalid_argument("invalid relative horizontal measurement, interpolation or weight");
    }
  }

  bool Evaluate(double const* const* parameters, double* residuals, double** jacobians) const override {
    return EvaluateWithMinimalJacobians(parameters, residuals, jacobians, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* parameters, double* residuals,
                                    double** jacobians, double** minimal) const override {
    const auto fail = [&] {
      // Upstream marginalization currently ignores Evaluate's boolean. Leave
      // no uninitialized contribution if a stored linearization is degenerate.
      std::fill_n(residuals, 2, 0.0);
      for (size_t i = 0; i < 4; ++i) {
        if (jacobians && jacobians[i]) std::fill_n(jacobians[i], 14, 0.0);
        if (minimal && minimal[i]) std::fill_n(minimal[i], 12, 0.0);
      }
      return false;
    };
    for (size_t i = 0; i < 4; ++i) {
      for (size_t j = 0; j < 7; ++j) {
        if (!std::isfinite(parameters[i][j])) return fail();
      }
    }
    if (minimal == nullptr) {
      return autodiff_.Evaluate(parameters, residuals, jacobians) || fail();
    }

    using Ambient = Eigen::Matrix<double, 2, 7, Eigen::RowMajor>;
    using Tangent = Eigen::Matrix<double, 2, 6, Eigen::RowMajor>;
    std::array<Ambient, 4> storage;
    std::array<double*, 4> ambient{};
    for (size_t i = 0; i < 4; ++i) {
      ambient[i] = jacobians && jacobians[i] ? jacobians[i] : minimal[i] ? storage[i].data() : nullptr;
    }
    if (!autodiff_.Evaluate(parameters, residuals, ambient.data())) return fail();
    for (size_t i = 0; i < 4; ++i) {
      if (!minimal[i]) continue;
      Eigen::Matrix<double, 7, 6, Eigen::RowMajor> plus;
      if (!PoseManifold::plusJacobian(parameters[i], plus.data())) return fail();
      Eigen::Map<Tangent> jacobian(minimal[i]);
      jacobian.noalias() = Eigen::Map<const Ambient>(ambient[i]) * plus;
    }
    return true;
  }

  size_t residualDim() const override { return 2; }
  size_t parameterBlocks() const override { return 4; }
  size_t parameterBlockDim(size_t i) const override { return parameter_block_sizes().at(i); }
  std::string typeInfo() const override { return "RelativeHorizontalError"; }

 private:
  struct Prediction {
    double u, v, x, y, inv_sigma;

    template <typename T>
    bool operator()(const T* a, const T* b, const T* c, const T* d, T* residual) const {
      using std::sqrt;
      // OKVIS pose storage is [p_x,p_y,p_z,q_x,q_y,q_z,q_w]. Interpolate
      // only the reference rotation, using shortest-arc normalized lerp.
      T dot = T(0);
      T norm_a = T(0), norm_b = T(0);
      for (size_t i = 3; i < 7; ++i) {
        dot += a[i] * b[i];
        norm_a += a[i] * a[i];
        norm_b += b[i] * b[i];
      }
      if (!(norm_a > T(1e-12) && norm_b > T(1e-12))) return false;
      if (u > 0.0 && u < 1.0 && !(dot * dot > T(1e-12) * norm_a * norm_b)) return false;
      const T sign = dot < T(0) ? T(-1) : T(1);
      T q[4];
      T norm = T(0);
      for (size_t i = 0; i < 4; ++i) {
        q[i] = T(1.0 - u) * a[i + 3] / sqrt(norm_a) + sign * T(u) * b[i + 3] / sqrt(norm_b);
        norm += q[i] * q[i];
      }
      // The horizontal projection of R_WB * body_forward (x axis).
      const T f_x = T(1) - T(2) * (q[1] * q[1] + q[2] * q[2]) / norm;
      const T f_y = T(2) * (q[0] * q[1] + q[3] * q[2]) / norm;
      const T horizontal_norm_sq = f_x * f_x + f_y * f_y;
      if (!(horizontal_norm_sq > T(1e-12))) return false;
      const T normalizer = T(inv_sigma) / sqrt(horizontal_norm_sq);

      const T dx = T(1.0 - v) * c[0] + T(v) * d[0] - T(1.0 - u) * a[0] - T(u) * b[0];
      const T dy = T(1.0 - v) * c[1] + T(v) * d[1] - T(1.0 - u) * a[1] - T(u) * b[1];
      residual[0] = normalizer * (f_x * dx + f_y * dy) - T(inv_sigma * x);
      residual[1] = normalizer * (f_y * dx - f_x * dy) - T(inv_sigma * y);
      return true;
    }
  };

  ::ceres::AutoDiffCostFunction<Prediction, 2, 7, 7, 7, 7> autodiff_;
};

}  // namespace ceres
}  // namespace okvis
