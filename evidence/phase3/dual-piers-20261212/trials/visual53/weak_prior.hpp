#pragma once
#include <cmath>
#include <cstddef>

namespace weak_prior {
// Both native GP3P passes execute synchronously in dataAssociationAndInitialization.
// Retain the final decision on this frame only. A last-frame pass can add matches
// after the keyframe pass. No third random draw changes the estimator's sequence.
struct Support {
  std::size_t candidates = 0;
  std::size_t inliers = 0;
  bool valid = false;
  bool attempted = false;

  bool needsCheck(std::size_t floor) const {
    return attempted && (!valid || inliers < floor);
  }
};

inline bool keep(double squaredAngularScore, double threshold) {
  return std::isfinite(squaredAngularScore) && squaredAngularScore >= 0.
      && squaredAngularScore < threshold;
}
}
