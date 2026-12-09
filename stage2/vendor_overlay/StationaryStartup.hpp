#pragma once

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string_view>

namespace okvis {
namespace startup {

enum class Mode { unconfirmed, supported, legacyReplay };

inline Mode parseMode(std::string_view value) {
  if (value.empty() || value == "unconfirmed") return Mode::unconfirmed;
  if (value == "supported_stationary") return Mode::supported;
  if (value == "legacy_replay") return Mode::legacyReplay;
  throw std::invalid_argument("Invalid STAGE2_VIO_STARTUP_MODE");
}

// An operator or fixture must physically support the sensor package for the
// entire first three seconds. IMU checks are vetoes, not proof of zero speed.
constexpr std::uint64_t confirmationNs = 3000000000ULL;
constexpr std::uint64_t minimumSpanNs = 1000000000ULL;

template <typename ImuQueue>
const char* selectStationaryPrefix(Mode mode, std::uint64_t firstStamp, std::uint64_t frame,
                                  double rate, double gravity, ImuQueue& samples) {
  if (mode != Mode::supported) return "stationary_support_unconfirmed";
  if (!firstStamp || frame < firstStamp || frame - firstStamp > confirmationNs)
    return "outside_confirmed_startup_interval";
  if (!(std::isfinite(rate) && rate > 0.0 && std::isfinite(gravity) && gravity > 0.0))
    return "invalid_imu_configuration";
  while (!samples.empty() && samples.back().timeStamp.toNSec() > frame) samples.pop_back();
  if (samples.size() < 3 || samples.front().timeStamp.toNSec() != firstStamp)
    return "insufficient_stationary_imu";
  const auto last = samples.back().timeStamp.toNSec();
  if (last < firstStamp || last - firstStamp < minimumSpanNs) return "insufficient_stationary_imu";
  const double maxGapNs = 2.5e9 / rate;
  if (frame - last > maxGapNs) return "stationary_imu_gap";

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  auto previous = firstStamp;
  bool first = true;
  for (const auto& sample : samples) {
    const auto t = sample.timeStamp.toNSec();
    if (!first && (t <= previous || t - previous > maxGapNs)) return "stationary_imu_gap";
    first = false;
    previous = t;
    const auto& a = sample.measurement.accelerometers;
    const auto& w = sample.measurement.gyroscopes;
    if (!a.allFinite() || !w.allFinite()) return "invalid_stationary_imu";
    if (w.norm() > 0.035) return "stationary_gyro_veto";
    mean += a;
  }
  mean /= samples.size();
  if (std::abs(mean.norm() - gravity) > 0.15) return "stationary_gravity_norm_veto";
  for (const auto& sample : samples)
    if ((sample.measurement.accelerometers - mean).norm() > 0.12)
      return "stationary_acceleration_veto";
  return nullptr;
}

}  // namespace startup
}  // namespace okvis
