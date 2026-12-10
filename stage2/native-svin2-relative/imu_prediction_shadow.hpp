#pragma once

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <mutex>
#include <optional>
#include <sstream>

#include <okvis/ceres/ImuError.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>

namespace okvis {

// A separate ROS output, patterned after the two-callback design in OKVIS2.
// Reuse SVIn2's actual integration and optimized biases, not the old odometry
// with a new header. Prediction covariance is not yet available, so no control
// consumer is authorized by this output.
class ImuPredictionShadow {
 public:
  ImuPredictionShadow(rclcpp::Node& node, const ImuParameters& params)
      : params_(params), clock_(node.get_clock()),
        pub_(node.create_publisher<std_msgs::msg::String>("imu_prediction_shadow", rclcpp::SensorDataQoS())) {}

  void quality(const Time& t, bool valid) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (t.toNSec() <= qualityNs_) return;
    qualityNs_ = t.toNSec();
    qualityValid_ = valid;
    if (!valid) anchor_.reset();
  }

  void optimized(const Time& t, const kinematics::Transformation& pose,
                 const SpeedAndBias& speedBias) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (t.toNSec() != qualityNs_ || !qualityValid_) return;
    if (!pose.T().allFinite() || !speedBias.allFinite()) {
      anchor_.reset();
      return;
    }
    if (!anchor_ || t > anchor_->time) anchor_ = Anchor{t, pose, speedBias};
  }

  void imu(const sensor_msgs::msg::Imu& msg) {
    if (msg.header.frame_id != "bluerov2/imu" || msg.header.stamp.sec < 0 ||
        msg.header.stamp.nanosec >= 1000000000u) return;
    ImuMeasurement sample;
    sample.timeStamp = Time(msg.header.stamp.sec, msg.header.stamp.nanosec);
    const auto& a = msg.linear_acceleration;
    const auto& w = msg.angular_velocity;
    sample.measurement.accelerometers = Eigen::Vector3d(a.x, a.y, a.z);
    sample.measurement.gyroscopes = Eigen::Vector3d(w.x, w.y, w.z);
    const auto tick = sample.timeStamp.toNSec();
    if (!tick || !sample.measurement.accelerometers.allFinite() || !sample.measurement.gyroscopes.allFinite()) {
      std::lock_guard<std::mutex> lock(mutex_);
      imu_.clear();  // a later interval may not silently interpolate across invalid input
      return;
    }

    std::optional<Anchor> state;
    ImuMeasurementDeque support;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!imu_.empty() && sample.timeStamp <= imu_.back().timeStamp) {
        if (sample.timeStamp == imu_.back().timeStamp) return;
        imu_.clear();
        anchor_.reset();
        qualityNs_ = 0;
        qualityValid_ = false;
      }
      imu_.push_back(sample);
      while (imu_.size() > 64 || (imu_.size() > 1 && tick-imu_[1].timeStamp.toNSec() > 500000000u))
        imu_.pop_front();
      if (!anchor_ || anchor_->time >= sample.timeStamp ||
          tick-anchor_->time.toNSec() > 250000000u || imu_.front().timeStamp > anchor_->time) return;
      auto first = imu_.begin();
      for (auto it = first; it != imu_.end() && it->timeStamp <= anchor_->time; ++it) first = it;
      auto prev = first;
      for (auto it = std::next(first); it != imu_.end(); ++it, ++prev)
        if (it->timeStamp.toNSec()-prev->timeStamp.toNSec() > 30000000u) return;
      support.assign(first, imu_.end());
      state = anchor_;
    }

    const auto start = std::chrono::steady_clock::now();
    if (ceres::ImuError::propagation(support, params_, state->pose, state->speedBias,
                                     state->time, sample.timeStamp) <= 0 ||
        !state->pose.T().allFinite() || !state->speedBias.allFinite()) return;
    const double ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    const auto now = clock_->now().nanoseconds();
    if (!clock_->ros_time_is_active() || now <= 0) return;
    const auto pos = state->pose.r();
    const auto q = state->pose.q();
    const auto v = state->speedBias.head<3>();
    std::ostringstream json;
    json << std::setprecision(17) << "{\"source_ns\":" << tick
         << ",\"anchor_ns\":" << state->time.toNSec() << ",\"clock_ns\":" << now
         << ",\"position_world_m\":[" << pos.x() << ',' << pos.y() << ',' << pos.z()
         << "],\"velocity_world_mps\":[" << v.x() << ',' << v.y() << ',' << v.z()
         << "],\"orientation_world_from_imu_xyzw\":[" << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w()
         << "],\"propagation_ms\":" << ms << ",\"control_valid\":false}";
    std_msgs::msg::String result;
    result.data = json.str();
    {
      // Do not emit after an invalidating or superseding optimization.
      std::lock_guard<std::mutex> lock(mutex_);
      if (!anchor_ || anchor_->time != state->time) return;
      pub_->publish(result);
    }
  }

 private:
  struct Anchor {
    Time time;
    kinematics::Transformation pose;
    SpeedAndBias speedBias;
  };
  ImuParameters params_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::mutex mutex_;
  ImuMeasurementDeque imu_;
  std::optional<Anchor> anchor_;
  std::uint64_t qualityNs_ = 0;
  bool qualityValid_ = false;
};
}  // namespace okvis
