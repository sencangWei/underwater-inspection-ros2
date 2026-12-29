#include "sonar_queue.hpp"
#include <iostream>
#include <stdexcept>

using namespace b0sonar;

static void add(int sensor, uint64_t ns) {
  push({ns, sensor, {Eigen::Vector3d::Zero()}});
}

static void check(uint64_t prev, uint64_t now, std::initializer_list<uint64_t> expected) {
  const auto pings = take_latest_after(prev, now);
  std::vector<uint64_t> stamps(3);
  for (const auto& ping : pings) {
    if (ping.ns <= prev || ping.ns > now || stamps.at(ping.sensor) != 0) {
      std::cerr << "Invalid selection at " << now << " sensor=" << ping.sensor << " ns=" << ping.ns << '\n';
      throw std::runtime_error("window or uniqueness violated");
    }
    stamps[ping.sensor] = ping.ns;
  }
  if (stamps != std::vector<uint64_t>(expected)) throw std::runtime_error("wrong per-sensor selection");
}

int main() {
  // C17 frame 1. Starboard is already in the queue, 30 ms ahead.
  add(0, 80430528000);
  add(2, 80490528000);
  add(1, 80405528000);
  check(0, 80460528000, {80430528000, 80405528000, 0});
  check(80460528000, 80565528000, {0, 0, 80490528000});

  // Frame 16. Mix the regular and early arrivals observed across replays.
  add(0, 83025528000);
  add(1, 83150528000);
  add(2, 83685528000);
  add(0, 83110528000);
  add(0, 83640528000);
  add(1, 83560528000);
  check(83025528000, 83195528000, {83110528000, 83150528000, 0});
  check(83195528000, 83385528000, {0, 0, 0});
  check(83385528000, 83595528000, {0, 83560528000, 0});
  check(83595528000, 83685528000, {83640528000, 0, 83685528000});
  if (!queue.empty()) throw std::runtime_error("stale backlog");
  std::cout << "six windows passed\n";
}
