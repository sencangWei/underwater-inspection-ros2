#pragma once

#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace okvis::stage2_relative {
inline bool acousticNativeRequested() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_ACOUSTIC_NATIVE");
    if (!value || !*value) return false;
    if (std::string(value) != "1") throw std::runtime_error("invalid STAGE2_ACOUSTIC_NATIVE");
    return true;
  }();
  return enabled;
}

inline constexpr std::uint64_t acousticStateStepNs = 100000000;
inline constexpr std::uint64_t acousticImuMaxGapNs = 60000000;
// Nominal accepted nonoverlapping MSIS pairs are about 5.25 s apart.
inline constexpr std::uint64_t acousticCorrectionFreshNs = 6500000000ULL;
// About 4.8 source seconds to cover a 3.5 s anchor span, 0.9 s
// closing half-sweep and delayed frontend dispatch. Missing anchors still reject.
inline constexpr std::int64_t acousticMinimumWindowStates = 48;
}  // namespace okvis::stage2_relative
