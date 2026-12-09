#pragma once

#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace okvis { namespace stage2_relative {

// Experimental resolution-scale weight, not a calibrated field covariance.
constexpr double sigmaMeters = 0.08;
constexpr std::uint64_t maximumBracketNs = 250000000;
constexpr std::uint64_t maximumTimeNs = std::uint64_t(1) << 62;

struct Measurement {
  std::uint64_t referenceNs, movingNs, availableNs, supportFirstNs, supportLastNs;
  double x, y;
};

inline bool parseMeasurement(const std::string& line, Measurement& m) {
  std::istringstream fields(line);
  std::string token;
  for (auto* stamp : {&m.referenceNs, &m.movingNs, &m.availableNs, &m.supportFirstNs, &m.supportLastNs}) {
    if (!(fields >> token)) return false;
    const auto parsed = std::from_chars(token.data(), token.data()+token.size(), *stamp);
    if (parsed.ec != std::errc{} || parsed.ptr != token.data()+token.size()) return false;
  }
  return (fields >> m.x >> m.y) && !(fields >> token)
         && std::isfinite(m.x) && std::isfinite(m.y) && m.supportFirstNs
         && m.supportFirstNs <= m.referenceNs && m.referenceNs < m.movingNs
         && m.movingNs <= m.supportLastNs && m.supportLastNs <= m.availableNs
         && m.availableNs <= maximumTimeNs;
}

inline bool streamRequested() {
  const char* stream = std::getenv("STAGE2_RELATIVE_XY_STREAM");
  if (!stream || !*stream) return false;
  if (std::string(stream) != "1") throw std::runtime_error("invalid STAGE2_RELATIVE_XY_STREAM");
  return true;
}

class Replay {
 public:
  Replay() {
    const char* mode = std::getenv("STAGE2_RELATIVE_XY_MODE");
    const char* path = std::getenv("STAGE2_RELATIVE_XY_MANIFEST");
    streaming = streamRequested();
    if (!mode || !*mode) {
      if (streaming) throw std::runtime_error("missing STAGE2_RELATIVE_XY_MODE for stream");
      return;
    }
    const std::string value(mode);
    if (value != "on" && value != "off") throw std::runtime_error("invalid STAGE2_RELATIVE_XY_MODE");
    enabled = value == "on";
    if (streaming) {
      if (path && *path) throw std::runtime_error("stream and relative manifest are mutually exclusive");
      return;
    }
    if (!path || !*path) throw std::runtime_error("missing stage2 acoustic relative manifest");
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot read stage2 acoustic relative manifest");
    for (std::string line; std::getline(input,line); ) {
      if (line.empty()) continue;
      Measurement m{};
      if (!parseMeasurement(line, m) || measurements.size() >= 32
          || (!measurements.empty() && (m.supportFirstNs <= measurements.back().supportLastNs
                                        || m.availableNs <= measurements.back().availableNs))) {
        throw std::runtime_error("invalid, duplicate, or shared-support stage2 relative measurement");
      }
      measurements.push_back(m);
    }
    if (!input.eof() || measurements.empty()) throw std::runtime_error("empty or unreadable stage2 relative manifest");
  }

  bool enabled = false, streaming = false;
  std::vector<Measurement> measurements;
};
}}  // namespace okvis::stage2_relative
