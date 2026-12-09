#pragma once

#include "RelativeReplayConfig.hpp"

#include <algorithm>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace okvis { namespace stage2_relative {

// Diagnostic stream only. Compare source nanoseconds, never process wall time.
constexpr std::uint64_t streamMaxTransportNs = 1000000000;
constexpr std::size_t streamCapacity = 32;

struct StreamPending {
  Measurement measurement;
  std::uint64_t receivedNs;

  std::uint64_t readyNs() const { return std::max(receivedNs, measurement.availableNs); }
  bool expiredAt(std::uint64_t frameNs) const {
    return frameNs >= readyNs() && frameNs - readyNs() > streamMaxTransportNs;
  }
};

// No calls into the estimator or ROS under this lock. Bounded copy-in/copy-out only.
class StreamIngress {
 public:
  const char* push(const std::string& line, std::uint64_t receivedNs, Measurement& parsed) {
    if (line.size() > 256 || line.find_first_not_of("0123456789+-.eE \t") != std::string::npos ||
        !parseMeasurement(line, parsed))
      return "malformed";
    if (!receivedNs || receivedNs > maximumTimeNs) return "invalid_clock";
    if (receivedNs >= parsed.availableNs && receivedNs - parsed.availableNs > streamMaxTransportNs)
      return "stale_on_receipt";
    if (parsed.availableNs > receivedNs && parsed.availableNs - receivedNs > maximumBracketNs)
      return "clock_lead";

    std::lock_guard<std::mutex> lock(mutex_);
    if (receivedNs < lastReceivedNs_) return "clock_regressed";
    if (parsed.referenceNs == lastAccepted_.referenceNs && parsed.movingNs == lastAccepted_.movingNs)
      return "duplicate";
    if (parsed.availableNs <= lastAccepted_.availableNs) return "out_of_order";
    if (parsed.supportFirstNs <= lastAccepted_.supportLastNs) return "shared_support";
    if (pending_.size() >= streamCapacity) return "queue_full";
    pending_.push_back({parsed, receivedNs});
    lastAccepted_ = parsed;
    lastReceivedNs_ = receivedNs;
    return "queued";
  }

  std::vector<StreamPending> drainReady(std::uint64_t frameNs) {
    std::vector<StreamPending> ready;
    std::lock_guard<std::mutex> lock(mutex_);
    while (!pending_.empty() && pending_.front().readyNs() <= frameNs) {
      ready.push_back(pending_.front());
      pending_.pop_front();
    }
    return ready;
  }

 private:
  std::mutex mutex_;
  std::deque<StreamPending> pending_;
  Measurement lastAccepted_{};
  std::uint64_t lastReceivedNs_{0};
};
}}  // namespace okvis::stage2_relative
