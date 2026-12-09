#include <okvis/StationaryStartup.hpp>

#include <cassert>
#include <deque>
#include <limits>
#include <string_view>

using okvis::startup::Mode;
using okvis::startup::selectStationaryPrefix;

struct Sample {
  struct Stamp {
    std::uint64_t ns;
    std::uint64_t toNSec() const { return ns; }
  } timeStamp;
  struct VectorPair {
    Eigen::Vector3d accelerometers;
    Eigen::Vector3d gyroscopes;
  } measurement;
};

int main() {
  constexpr std::uint64_t first = 70000000000ULL;
  constexpr std::uint64_t frame = first + 1100000000ULL;
  std::deque<Sample> held;
  for (int i = 0; i <= 57; ++i)
    held.push_back({{first + i * 20000000ULL}, {{0.003 * (i % 2), 0, -9.81}, {0, 0.001, 0}}});
  held.back().measurement.accelerometers.x() = 6.0;  // outside the camera timestamp

  assert(okvis::startup::parseMode("") == Mode::unconfirmed);
  assert(okvis::startup::parseMode("legacy_replay") == Mode::legacyReplay);
  bool invalidModeRejected = false;
  try {
    static_cast<void>(okvis::startup::parseMode("force"));
  } catch (const std::invalid_argument&) {
    invalidModeRejected = true;
  }
  assert(invalidModeRejected);
  auto candidate = held;
  auto result = [&](Mode mode, std::uint64_t t) {
    const char* error = selectStationaryPrefix(mode, first, t, 50.0, 9.81, candidate);
    return error ? std::string_view(error) : std::string_view();
  };
  assert(result(Mode::unconfirmed, frame) == "stationary_support_unconfirmed");
  assert(result(Mode::supported, frame).empty());
  assert(candidate.back().timeStamp.toNSec() == frame);
  assert(result(Mode::supported, first + 3000000001ULL) == "outside_confirmed_startup_interval");
  candidate = held;
  assert(result(Mode::supported, first + 980000000ULL) == "insufficient_stationary_imu");
  candidate = held;
  candidate.erase(candidate.begin() + 15, candidate.begin() + 20);
  assert(result(Mode::supported, frame) == "stationary_imu_gap");
  candidate = held;
  candidate[10].measurement.gyroscopes.x() = 0.1;
  assert(result(Mode::supported, frame) == "stationary_gyro_veto");
  candidate = held;
  candidate[10].measurement.accelerometers.x() = 0.25;
  assert(result(Mode::supported, frame) == "stationary_acceleration_veto");
  candidate = held;
  candidate[10].measurement.accelerometers.x() = std::numeric_limits<double>::quiet_NaN();
  assert(result(Mode::supported, frame) == "invalid_stationary_imu");
}
