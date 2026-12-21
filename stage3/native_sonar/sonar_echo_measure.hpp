#pragma once
#include "sonar_geometry.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <string>

namespace b0sonar {

inline bool echo_sonar_enabled() {
  static const bool on = [] {
    const char* v = std::getenv("B0_SVIN2_ECHO_SONAR");
    return v && std::string(v) == "1";
  }();
  return on;
}

// Restore the earlier SVIn2 sonar-measurement factor path: feed selected
// Echo beams as (range, heading) measurements to SonarError, which associates
// them with initialized visual landmarks in the estimator.
inline void feed_echo_sonar(const sensor_msgs::msg::Image::ConstSharedPtr& m,
                            const std::function<void(double, uint32_t, double, double)>& emit) {
  if (!m || m->encoding != "8UC1" || m->width != 256 || m->height != 256 ||
      m->step < 256 || m->data.size() < 256u * m->step || m->header.stamp.sec < 0) {
    return;
  }
  const double bin_m = (30.0 - 0.2) / 256.0;
  const double max_range = 12.0;
  // Use a bounded number of beams per ping to keep landmark association cheap.
  for (int j = 0; j < 256; j += 8) {
    int best = 0;
    uint8_t peak = 0;
    for (int i = 0; i < 256; ++i) {
      const uint8_t v = m->data[static_cast<size_t>(i) * m->step + j];
      if (v > peak) {
        peak = v;
        best = i;
      }
    }
    if (peak < 18) continue;
    const double range = 0.2 + (255 - best + 0.5) * bin_m;
    if (range < 0.2 || range > max_range) continue;
    const double heading = std::atan2(echo_dirs[j][1], echo_dirs[j][0]);
    // addSonarMeasurement requires strictly increasing timestamps; give each
    // beam of one ping its own sub-microsecond slot.
    uint64_t nsec = static_cast<uint64_t>(m->header.stamp.sec) * 1000000000ull +
                    static_cast<uint64_t>(m->header.stamp.nanosec) +
                    static_cast<uint64_t>(j) * 1000ull;
    emit(static_cast<double>(nsec / 1000000000ull), static_cast<uint32_t>(nsec % 1000000000ull),
         range, heading);
  }
}

// Canonical b0_msgs/SonarScan input for the restored SonarError path.  This
// reproduces the legacy stride-8 beam sample, intensity/range gate and
// sub-microsecond timestamp layout using the canonical message arrays.
template <class ScanMsg>
inline void feed_echo_sonar_scan(const ScanMsg& m,
                                 const std::function<void(double, uint32_t, double, double)>& emit) {
  const auto& ranges = m.ranges_m;
  const auto& intensities = m.intensities;
  const auto& azimuth = m.azimuth_rad;
  const size_t n = std::min(std::min(ranges.size(), intensities.size()), azimuth.size());
  if (n == 0 || m.header.stamp.sec < 0) return;
  const double max_range = 12.0;
  const uint64_t stamp_ns =
      static_cast<uint64_t>(m.header.stamp.sec) * 1000000000ull +
      static_cast<uint64_t>(m.header.stamp.nanosec);
  for (size_t j = 0; j < n; j += 8) {
    if (intensities[j] < 18.0f) continue;
    const double range = static_cast<double>(ranges[j]);
    if (!std::isfinite(range) || range < 0.2 || range > max_range) continue;
    const double heading = static_cast<double>(azimuth[j]);
    const uint64_t nsec = stamp_ns + static_cast<uint64_t>(j) * 1000ull;
    emit(static_cast<double>(nsec / 1000000000ull),
         static_cast<uint32_t>(nsec % 1000000000ull), range, heading);
  }
}

}  // namespace b0sonar
