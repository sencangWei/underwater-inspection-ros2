#pragma once

#include <cmath>
#include <sstream>
#include <okvis/StationaryStartup.hpp>
#include <okvis/Measurements.hpp>
#include <okvis/Parameters.hpp>
#include <okvis/ceres/ErrorInterface.hpp>
#include <okvis/ceres/PoseManifold.hpp>
#include <ceres/sized_cost_function.h>

namespace b0 {

// Only called for the first frame after selectStationaryPrefix has accepted
// a physically supported interval. No IMU sample after this frame is used.
struct SupportedStart {
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  Eigen::Vector3d bias = Eigen::Vector3d::Zero();
  double gyroVariance;
  double accelSigma;

  // Separate, short, physically supported interval collected by the B0
  // launcher. Only its gyro sum may refine the first bias. Never concatenate
  // IMU queues, bridge a missing interval or alter the propagation anchor.
  size_t warmSamples = 0;

  static size_t warmup(const char* packet, uint64_t firstImu,
                       const okvis::ImuParameters& imu, Eigen::Vector3d& sum) {
    if (!packet) return 0;
    std::istringstream input(packet);
    uint64_t camera, count;
    if (!(input >> camera >> count) || !count || count > 601 || camera >= firstImu) return 0;
    okvis::ImuMeasurementDeque early;
    uint64_t last = 0;
    for (uint64_t i = 0; i < count; ++i) {
      okvis::ImuMeasurement v;
      auto& g = v.measurement.gyroscopes;
      auto& a = v.measurement.accelerometers;
      uint64_t t;
      if (!(input >> t >> g.x() >> g.y() >> g.z() >> a.x() >> a.y() >> a.z()) ||
          t <= last || t > camera) return 0;
      v.timeStamp = okvis::Time(t / 1000000000ULL, t % 1000000000ULL);
      early.push_back(v);
      last = t;
    }
    using namespace okvis::startup;
    if (!(input >> std::ws).eof() || firstImu - last > confirmationNs ||
        selectStationaryPrefix(Mode::supported, early.front().timeStamp.toNSec(),
                               last, imu.rate, imu.g, early)) return 0;
    for (const auto& v : early) sum += v.measurement.gyroscopes;
    return early.size();
  }

  SupportedStart(const okvis::ImuMeasurementDeque& samples, const okvis::ImuParameters& imu,
                 const char* packet = nullptr) {
    for (const auto& sample : samples) {
      acceleration += sample.measurement.accelerometers;
      bias += sample.measurement.gyroscopes;
    }
    acceleration /= samples.size();
    const double scale = static_cast<double>(imu.rate) / samples.size();
    const double prior = imu.sigma_bg * imu.sigma_bg;
    warmSamples = warmup(packet, samples.front().timeStamp.toNSec(), imu, bias);
    const auto gyroCount = samples.size() + warmSamples;
    const double white = (static_cast<double>(imu.rate) / gyroCount) * imu.sigma_g_c * imu.sigma_g_c;
    gyroVariance = prior * white / (prior + white);
    bias *= prior / ((prior + white) * gyroCount);
    accelSigma = imu.sigma_a_c * std::sqrt(scale);
  }
};

// Mean specific force at rest. Tilt and accelerometer bias remain coupled.
// World translation, yaw and subsequent velocities are unobserved here.
class StaticAcceleration final : public ::ceres::SizedCostFunction<3,7,9>,
                                 public okvis::ceres::ErrorInterface {
 public:
  StaticAcceleration(const SupportedStart& start, double g)
      : observed_(start.acceleration), gravity_(0., 0., g), weight_(1. / start.accelSigma) {}

  size_t residualDim() const override { return 3; }
  size_t parameterBlocks() const override { return 2; }
  size_t parameterBlockDim(size_t i) const override { return i == 0 ? 7 : 9; }
  std::string typeInfo() const override { return "StaticAcceleration"; }
  bool Evaluate(double const* const* p, double* r, double** j) const override {
    return EvaluateWithMinimalJacobians(p, r, j, nullptr);
  }
  bool EvaluateWithMinimalJacobians(double const* const* p, double* r, double** j,
                                    double** jm) const override {
    const Eigen::Matrix3d R = Eigen::Map<const Eigen::Quaterniond>(p[0]+3).conjugate().toRotationMatrix();
    const Eigen::Map<const Eigen::Vector3d> bias(p[1]+6);
    Eigen::Map<Eigen::Vector3d> residual(r);
    residual = weight_ * (R * gravity_ + bias - observed_);
    if ((j && j[0]) || (jm && jm[0])) {
      using Pose = Eigen::Matrix<double,3,6,Eigen::RowMajor>;
      Pose J = Pose::Zero();
      J.col(3) = weight_ * gravity_.z() * R.col(1);
      J.col(4) = -weight_ * gravity_.z() * R.col(0);
      if (jm && jm[0]) Eigen::Map<Pose>(jm[0],3,6) = J;
      if (j && j[0]) {
        Eigen::Matrix<double,6,7,Eigen::RowMajor> lift;
        okvis::ceres::PoseManifold::liftJacobian(p[0], lift.data());
        Eigen::Map<Eigen::Matrix<double,3,7,Eigen::RowMajor>>(j[0],3,7) = J * lift;
      }
    }
    for (auto out : {j, jm}) {
      if (out && out[1]) {
        Eigen::Map<Eigen::Matrix<double,3,9,Eigen::RowMajor>> J(out[1]);
        J.setZero();
        J.rightCols<3>().diagonal().setConstant(weight_);
      }
    }
    return residual.allFinite();
  }
 private:
  Eigen::Vector3d observed_, gravity_;
  double weight_;
};
}  // namespace b0
