#pragma once
#include <Eigen/Geometry>
#ifdef B0SONAR_ROS
#include <sensor_msgs/msg/image.hpp>
#endif
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <algorithm>
#include <cmath>
#include "sonar_geometry.hpp"

namespace b0sonar {

inline bool enabled() {
  static const bool on = [] {
    const char* v = std::getenv("B0_NATIVE_SONAR");
    return v && std::string(v) == "1";
  }();
  return on;
}

inline bool echo_scan_enabled() {
  static const bool on = [] {
    const char* v = std::getenv("B0_SVIN2_ECHO_SCAN");
    return v && std::string(v) == "1";
  }();
  return on;
}

inline double max_range() {
  static const double limit = [] {
    const char* v = std::getenv("B0_NATIVE_SONAR_MAX_RANGE");
    if (!v) return 12.0;
    const double x = std::atof(v);
    return x > 1.0 ? x : 12.0;
  }();
  return limit;
}

struct Ping {
  uint64_t ns = 0;
  int sensor = -1;
  std::vector<Eigen::Vector3d> points;  // body/IMU frame FRD, including mount arm
};

inline std::mutex mutex;
inline std::deque<Ping> queue;
constexpr size_t kQueueLimit = 256;

inline void push(Ping p) {
  if (p.points.empty()) return;
  std::lock_guard<std::mutex> lock(mutex);
  if (!queue.empty() && p.ns <= queue.back().ns && p.sensor == queue.back().sensor) return;
  queue.push_back(std::move(p));
  while (queue.size() > kQueueLimit) queue.pop_front();
}

// Return the newest unconsumed ping per sensor. Older pending pings of the same
// sensor are discarded so a slow estimator never builds a stale backlog.
inline std::vector<Ping> take_latest_after(uint64_t after_ns) {
  std::lock_guard<std::mutex> lock(mutex);
  Ping latest[3];
  bool have[3] = {false, false, false};
  while (!queue.empty()) {
    Ping p = std::move(queue.front());
    queue.pop_front();
    if (p.ns <= after_ns || p.sensor < 0 || p.sensor > 2) continue;
    if (!have[p.sensor] || p.ns > latest[p.sensor].ns) {
      latest[p.sensor] = std::move(p);
      have[p.sensor] = true;
    }
  }
  std::vector<Ping> out;
  for (int s = 0; s < 3; ++s)
    if (have[s]) out.push_back(std::move(latest[s]));
  return out;
}

#ifdef B0SONAR_ROS
template <size_t N>
inline void decode_image(const sensor_msgs::msg::Image::ConstSharedPtr& m,
                         int sensor, double range_min, double range_max,
                         const double (&arm)[3], const double (&dirs)[N][3]) {
  if (!m || m->encoding != "8UC1" || m->width != static_cast<uint32_t>(N) ||
      m->height != 256 || m->step < N || m->data.size() < 256u * m->step ||
      m->header.stamp.sec < 0) {
    return;
  }
  Ping ping;
  ping.ns = uint64_t(m->header.stamp.sec) * 1000000000ULL + m->header.stamp.nanosec;
  ping.sensor = sensor;
  const double bin_m = (range_max - range_min) / 256.0;
  ping.points.reserve(N / 3);
  for (size_t j = 0; j < N; ++j) {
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
    const double range = range_min + (255 - best + 0.5) * bin_m;
    if (range < range_min || range > max_range()) continue;
    ping.points.emplace_back(arm[0] + dirs[j][0] * range,
                             arm[1] + dirs[j][1] * range,
                             arm[2] + dirs[j][2] * range);
  }
  push(std::move(ping));
}

inline void receive_echo(const sensor_msgs::msg::Image::ConstSharedPtr m) {
  decode_image<256>(m, 0, 0.2, 30.0, echo_arm, echo_dirs);
}

inline void receive_omni_port(const sensor_msgs::msg::Image::ConstSharedPtr m) {
  decode_image<128>(m, 1, 0.5, 30.0, omni_port_arm, omni_port_dirs);
}

inline void receive_omni_stbd(const sensor_msgs::msg::Image::ConstSharedPtr m) {
  decode_image<128>(m, 2, 0.5, 30.0, omni_stbd_arm, omni_stbd_dirs);
}

// Canonical b0_msgs/SonarScan input for the native sonar map factors.  The
// message carries body-FRD beam angles/ranges and the profile mount arm; no
// raw Echo image subscription is needed when B0_SVIN2_ECHO_SCAN=1.
template <class ScanMsg>
inline void push_echo_scan(const ScanMsg& m) {
  const auto& ranges = m.ranges_m;
  const auto& azimuth = m.azimuth_rad;
  const auto& elevation = m.elevation_rad;
  const auto& intensity = m.intensities;
  const size_t n = std::min(std::min(ranges.size(), azimuth.size()),
                            std::min(elevation.size(), intensity.size()));
  if (n == 0 || m.header.stamp.sec < 0) return;
  Ping ping;
  ping.ns = uint64_t(m.header.stamp.sec) * 1000000000ULL + m.header.stamp.nanosec;
  ping.sensor = 0;
  ping.points.reserve(n / 3);
  const double ax = m.profile.mount_xyz_m[0];
  const double ay = m.profile.mount_xyz_m[1];
  const double az = m.profile.mount_xyz_m[2];
  for (size_t j = 0; j < n; ++j) {
    if (intensity[j] < 18.0f) continue;
    const double range = static_cast<double>(ranges[j]);
    if (!std::isfinite(range) || range < 0.2 || range > max_range()) continue;
    const double a = static_cast<double>(azimuth[j]);
    const double e = static_cast<double>(elevation[j]);
    const double ce = std::cos(e);
    ping.points.emplace_back(
        ax + ce * std::cos(a) * range,
        ay + ce * std::sin(a) * range,
        az + std::sin(e) * range);
  }
  push(std::move(ping));
}

#endif  // B0SONAR_ROS

}  // namespace b0sonar
