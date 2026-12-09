#pragma once

#include <algorithm>
#include <array>
#include <memory>
#include <utility>

#include <okvis/ceres/PoseError.hpp>

namespace okvis::ceres {

// Keep precisely the original weighted tilt rows. Translation and yaw are still
// discarded and re-anchored by the normal OKVIS gauge-fix logic.
class AcousticTiltRows final : public ::ceres::SizedCostFunction<2, 7>, public ErrorInterface {
 public:
  explicit AcousticTiltRows(std::shared_ptr<const PoseError> original) : original_(std::move(original)) {}

  bool Evaluate(double const* const* parameters, double* residuals, double** jacobians) const override {
    return EvaluateWithMinimalJacobians(parameters, residuals, jacobians, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* parameters, double* residuals, double** jacobians,
                                    double** minimal) const override {
    std::array<double, 6> fullResidual{};
    std::array<double, 6*7> fullAmbient{};
    std::array<double, 6*6> fullMinimal{};
    const bool wantAmbient = jacobians && jacobians[0];
    const bool wantMinimal = minimal && minimal[0];
    double* ambient = fullAmbient.data();
    double* local = fullMinimal.data();
    // PoseError needs an ambient buffer even for minimal-only evaluation.
    if (!original_->EvaluateWithMinimalJacobians(parameters, fullResidual.data(),
          wantAmbient || wantMinimal ? &ambient : nullptr, wantMinimal ? &local : nullptr)) return false;
    residuals[0] = fullResidual[3];
    residuals[1] = fullResidual[4];
    if (wantAmbient) std::copy_n(ambient + 3*7, 2*7, jacobians[0]);
    if (wantMinimal) std::copy_n(local + 3*6, 2*6, minimal[0]);
    return true;
  }

  size_t residualDim() const override { return 2; }
  size_t parameterBlocks() const override { return 1; }
  size_t parameterBlockDim(size_t i) const override { return parameter_block_sizes().at(i); }
  std::string typeInfo() const override { return "AcousticTiltRows"; }

 private:
  std::shared_ptr<const PoseError> original_;
};

}  // namespace okvis::ceres
