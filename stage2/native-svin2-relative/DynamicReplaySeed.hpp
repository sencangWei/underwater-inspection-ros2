#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <istream>
#include <optional>
#include <stdexcept>
#include <string>

namespace okvis::stage2_relative {

struct DynamicReplaySeed {
  std::uint64_t referenceNs = 0, availableNs = 0, frameNs = 0;
  Eigen::Vector3d velocityBody;
  Eigen::Vector3d gravityBody;

  Eigen::Quaterniond worldFromBody() const {
    const Eigen::Vector3d up = -gravityBody.normalized();
    const Eigen::Vector3d forward = (Eigen::Vector3d::UnitX() - up.x() * up).normalized();
    Eigen::Matrix3d basis;
    basis.row(0) = forward.transpose();
    basis.row(1) = up.cross(forward).transpose();
    basis.row(2) = up.transpose();
    return Eigen::Quaterniond(basis);
  }
};

inline bool parseDynamicSeed(std::istream& in, DynamicReplaySeed& s) {
  std::string extra;
  return (in >> s.referenceNs >> s.availableNs >> s.frameNs
             >> s.velocityBody.x() >> s.velocityBody.y() >> s.velocityBody.z()
             >> s.gravityBody.x() >> s.gravityBody.y() >> s.gravityBody.z())
        && !(in >> extra) && in.eof() && s.referenceNs != 0
        && s.referenceNs <= s.availableNs && s.availableNs <= s.frameNs
        && s.frameNs - s.referenceNs <= 1000000000ULL && s.frameNs < (1ULL << 62)
        && s.velocityBody.allFinite() && s.gravityBody.allFinite()
        && s.velocityBody.norm() <= 1.0 && std::abs(s.gravityBody.norm() - 9.81) <= .05
        && std::abs(s.gravityBody.normalized().x()) < .95;
}

inline const std::optional<DynamicReplaySeed>& dynamicReplaySeed() {
  static const auto seed = []() -> std::optional<DynamicReplaySeed> {
    const char* path = std::getenv("STAGE2_DYNAMIC_REPLAY_SEED");
    if (!path || !*path) return {};
    if (const char* mode = std::getenv("STAGE2_VIO_STARTUP_MODE"); mode && *mode) {
      throw std::runtime_error("dynamic replay seed is mutually exclusive with a startup mode override");
    }
    DynamicReplaySeed s;
    std::ifstream in(path);
    if (!parseDynamicSeed(in, s)) {
      throw std::runtime_error("invalid or stale Stage 2 dynamic replay seed");
    }
    return s;
  }();
  return seed;
}
}  // namespace okvis::stage2_relative
