#pragma once

#include <ceres/sized_cost_function.h>
#include <Eigen/Core>
#include <okvis/Measurements.hpp>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/kinematics/Transformation.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>

namespace b0sonar {

inline bool zuptEnabled() {
  static const bool on = [] {
    const char* v = std::getenv("B0_ZUPT");
    return !(v && std::string(v) == "0");
  }();
  return on;
}

inline double zuptSigma() {
  static const double sigma = [] {
    const char* v = std::getenv("B0_ZUPT_SIGMA");
    if (!v) return 0.01;
    const double x = std::atof(v);
    return (std::isfinite(x) && x >= 0.001 && x <= 0.5) ? x : 0.01;
  }();
  return sigma;
}

// Continuous ZUPT detector: IMU must be quiet AND the propagated pose must
// barely move. The pose-motion check prevents false ZUPT during slow constant-
// velocity cruising where accelerometer/gyro can look quiet.
template <class ImuDeque>
inline bool stationaryWindow(const ImuDeque& imu, const okvis::Time& prevStamp,
                             const okvis::Time& curStamp,
                             const okvis::kinematics::Transformation& T_prev,
                             const okvis::kinematics::Transformation& T_cur,
                             double gravity) {
  const uint64_t prevNs = prevStamp.toNSec();
  const uint64_t curNs = curStamp.toNSec();
  if (!(curNs > prevNs)) return false;
  const double dt = (curStamp - prevStamp).toSec();
  if (!(dt > 0.02 && dt < 1.0)) return false;
  const double speed = (T_cur.r() - T_prev.r()).norm() / dt;
  const Eigen::Quaterniond q0 = T_prev.q().normalized();
  const Eigen::Quaterniond q1 = T_cur.q().normalized();
  const double dot = std::min(1.0, std::max(-1.0, std::abs(q0.dot(q1))));
  const double rotRate = 2.0 * std::acos(dot) / dt;
  if (speed > 0.03 || rotRate > 0.05) return false;

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  int count = 0;
  uint64_t firstNs = 0, lastNs = 0;
  for (const auto& sample : imu) {
    const uint64_t ns = sample.timeStamp.toNSec();
    if (ns <= prevNs || ns > curNs) continue;
    const auto& a = sample.measurement.accelerometers;
    const auto& w = sample.measurement.gyroscopes;
    if (!a.allFinite() || !w.allFinite()) return false;
    if (w.norm() > 0.05) return false;
    mean += a;
    if (!count) firstNs = ns;
    lastNs = ns;
    ++count;
  }
  if (count < 3 || lastNs <= firstNs || (lastNs - firstNs) < 30'000'000ULL) return false;
  mean /= static_cast<double>(count);
  if (std::abs(mean.norm() - gravity) > 0.20) return false;
  for (const auto& sample : imu) {
    const uint64_t ns = sample.timeStamp.toNSec();
    if (ns <= prevNs || ns > curNs) continue;
    if ((sample.measurement.accelerometers - mean).norm() > 0.15) return false;
  }
  return true;
}

// Zero-velocity residual on the 9-D speed/bias parameter block: velocity -> 0.
class ZeroVelocityError final : public ::ceres::SizedCostFunction<3, 9>,
                                public okvis::ceres::ErrorInterface {
 public:
  explicit ZeroVelocityError(double sigma)
      : sigma_(std::max(1e-4, sigma)) {}

  size_t residualDim() const override { return 3; }
  size_t parameterBlocks() const override { return 1; }
  size_t parameterBlockDim(size_t) const override { return 9; }
  std::string typeInfo() const override { return "B0ZeroVelocityError"; }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    return EvaluateWithMinimalJacobians(parameters, residuals, jacobians, nullptr);
  }

  bool EvaluateWithMinimalJacobians(double const* const* parameters,
                                    double* residuals, double** jacobians,
                                    double** minimal) const override {
    Eigen::Map<Eigen::Vector3d> r(residuals);
    r = Eigen::Map<const Eigen::Vector3d>(parameters[0]) / sigma_;
    auto set_jac = [this](double** buffers) {
      if (!buffers || !buffers[0]) return;
      Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> j(buffers[0]);
      j.setZero();
      j.leftCols<3>().diagonal().setConstant(1.0 / sigma_);
    };
    set_jac(jacobians);
    set_jac(minimal);
    return true;
  }

 private:
  double sigma_;
};

}  // namespace b0sonar
