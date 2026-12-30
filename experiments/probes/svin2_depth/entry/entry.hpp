#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <cstdint>
#include <vector>

namespace entry {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using NS = uint64_t;
struct Imu { NS t; V w, a; };
struct Pressure { NS t; double depth; };
struct Frame {
  NS t = 0;
  M R = M::Identity();  // sensor to local z-up
  V c = V::Zero(), lever = V::Zero();
  V alpha = V::Zero(), beta = V::Zero(); // previous IMU to this IMU, rotated to W
};
struct Result {
  NS stamp = 0;
  double s1 = 0, s2 = 0, depth = 0, depthRms = 0, posRms = 0;
  V g = V::Zero(), v = V::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};
bool integrate(const std::vector<Imu>&, const V& bg, const V& ba, const Frame&, Frame&);
const char* solve(const std::vector<Frame>&, const std::vector<Pressure>&, Result&);
struct Window {
  V bg = V::Zero(), ba = V::Zero();
  double gyroVariance = 0;
  Frame last;
  bool invalid = false;
  std::vector<Frame> frames;
  Result result;
  cv::Mat left;
  std::vector<cv::Point2f> pixels;
  std::vector<V> landmarks;
  const char* observe(NS t, const cv::Mat&, const cv::Mat&,
                      const std::vector<Imu>&, const std::vector<Pressure>&);
};
// addStates() is synchronous on the matching thread. Key the seed by the
// exact image timestamp to prevent application to any later state.
Window& window();
}  // namespace entry
