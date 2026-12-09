#pragma once

#include "DynamicReplaySeed.hpp"
#include <algorithm>
#include <mutex>
#include <sstream>

namespace okvis::stage2_relative {
inline bool dynamicLiveRequested() {
  const char* enabled = std::getenv("STAGE2_DYNAMIC_LIVE_START");
  if (!enabled || !*enabled) return false;
  if (std::string(enabled) != "1" || dynamicReplaySeed() || std::getenv("STAGE2_VIO_STARTUP_MODE"))
    throw std::runtime_error("live dynamic startup is mutually exclusive with other seed and startup modes");
  return true;
}

struct ReceivedLiveSeed {
  // The wire uses frameNs for the source-clock publication time, not a future camera stamp.
  DynamicReplaySeed seed;
  std::uint64_t receiptNs;
};

class DynamicLiveMailbox {
 public:
  static constexpr std::uint64_t maxAgeNs = 1000000000ULL;

  const char* push(const std::string& wire, std::uint64_t receiptNs, DynamicReplaySeed& parsed) {
    if (wire.size() > 300) return "malformed";
    std::istringstream in(wire);
    if (!parseDynamicSeed(in, parsed)) return "malformed";
    if (!receiptNs || receiptNs >= (1ULL << 62)) return "invalid_clock";
    if (parsed.frameNs > receiptNs && parsed.frameNs - receiptNs > 200000000ULL) return "ahead_of_clock";
    if (receiptNs > parsed.referenceNs && receiptNs - parsed.referenceNs > maxAgeNs) return "stale";
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_ && (receiptNs < pending_->receiptNs || parsed.referenceNs <= pending_->seed.referenceNs))
      return "duplicate_or_regressed";
    pending_ = ReceivedLiveSeed{parsed, receiptNs};
    return "queued";
  }

  std::optional<ReceivedLiveSeed> ready(std::uint64_t frameNs) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pending_ || frameNs < std::max(pending_->seed.frameNs, pending_->receiptNs)
        || frameNs - pending_->seed.referenceNs > maxAgeNs) return {};
    return pending_;
  }

 private:
  mutable std::mutex mutex_;
  std::optional<ReceivedLiveSeed> pending_;
};
}  // namespace okvis::stage2_relative
